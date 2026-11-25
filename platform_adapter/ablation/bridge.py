# Separate entry point cloned from cap/bridge.py to preserve all old release hashes.
# Only layout input and atomic JSON output differ; control/evaluation are unchanged.
"""Trusted Isaac process. Only this process owns scene reset and evaluator truth.

Files in private/ are evaluator artifacts. Public responses contain only sensors,
robot state, execution status and the final success/reason pair. This is an API
boundary for trusted generated programs, not an OS security sandbox.
"""
import argparse
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

sys.dont_write_bytecode = True
from platform_adapter.cap.equipment import ROOT, add_pipette
from platform_adapter.ablation.io import write_json
from platform_adapter.cap.geometry import vector3


class Bridge:
    def __init__(self, args):
        import torch
        from Data.task_registry import get_task_preset
        from Server.isaaclab_env_module import create_robot_simulation_session
        from isaaclab.sensors import Camera, CameraCfg
        from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
        from Data.DomainRandomization.scene_randomizer import RecordedSceneRandomization
        self.torch = torch
        self.task = get_task_preset('pick_up_the_tube')
        assert self.task.robot_id == 'franka_panda'
        layouts_path = Path(args.layouts).resolve()
        if not layouts_path.is_relative_to(ROOT):
            raise ValueError('Layouts must stay in Coding Agent')
        layouts = json.loads(layouts_path.read_text())['placements']
        layout = next(p for p in layouts if p['id'] == args.layout)
        self.path = Path(args.run).resolve()
        if not self.path.is_relative_to(ROOT):
            raise ValueError('All outputs must stay in Coding Agent')
        if (self.path / 'ready.json').exists():
            raise FileExistsError('Choose a new run directory')
        for directory in ['requests', 'replies', 'observations', 'private']:
            (self.path / directory).mkdir(parents=True, exist_ok=True)
        write_json(self.path / 'private/layout.json', layout)
        self.session = s = create_robot_simulation_session(
            self.task, camera_width=640, camera_height=640, sim_dt=1/60,
            create_sensor_cameras=False, enable_sensor_capture=True,
            domain_randomization_enabled=True, use_fabric=True)
        # Root stage is new/in-memory; referenced asset layers are never saved.
        s.scene_randomizer.prepare_recorded_scene_reset(RecordedSceneRandomization(layout['group_offsets']))
        self.sim, self.robot = s.sim, s.robot
        self.dt = float(self.sim.cfg.dt)
        self.sim.reset()
        self.robot.reset()
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos, self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos)
        self.robot.write_data_to_sim()
        self.robot.update(self.dt)
        self.cameras = {}
        for spec in s.camera_specs:
            self.cameras[spec.name] = Camera(CameraCfg(
                prim_path=spec.prim_path, update_period=0, width=640, height=640,
                data_types=['rgb', 'distance_to_image_plane'], spawn=None))
        # Pipette's RigidObject pose accessor subscribes to timeline reset.
        # Construct it before reset, otherwise its data buffers never initialize.
        from Data.Evaluation.task_success_evaluator import TubeTaskEvaluator
        self.evaluator = TubeTaskEvaluator(self.task, self.sim.device)
        self.evaluation_active = False
        self.sim.reset()
        self.robot.update(self.dt)
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos, self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos)
        self.robot.write_data_to_sim()
        for _ in range(20):
            self.sim.step(render=True)
            self.robot.update(self.dt)
        self.evaluator.reset_episode()
        pos, quat = self.evaluator.pose_accessor.get_pose()
        if pos is None or quat is None or not torch.isfinite(pos).all() or not torch.isfinite(quat).all():
            raise RuntimeError('Evaluator pose accessor failed initialization')
        self.elapsed = 0.
        self.target_pos = self.robot.data.body_pos_w[:, s.ee_body_id].clone()
        self.target_quat = self.robot.data.body_quat_w[:, s.ee_body_id].clone()
        self.grip = self.robot.data.joint_pos[:, s.gripper_joint_ids].clone()
        self.ik = DifferentialIKController(DifferentialIKControllerCfg(
            command_type='pose', ik_method='dls', ik_params={'lambda_val': .05}), 1, self.sim.device)
        self.obs_ids = set()
        self.closed = False
        self.actions = 0
        self.action_error = False
        from isaacsim.core.prims import XFormPrim
        self.hand_view = XFormPrim(self.task.robot_prim_path + '/panda_hand',
                                  name='cap_hand_render_check', reset_xform_properties=False)
        self.camera_views = {spec.name: XFormPrim(spec.prim_path, name='cap_' + spec.name,
                             reset_xform_properties=False) for spec in s.camera_specs}
        write_json(self.path / 'ready.json', {'pid': os.getpid(), 'task': self.task.task_id,
                   'camera_names': list(self.cameras), 'dt_s': self.dt})

    def start_evaluation(self):
        if self.evaluation_active:
            raise ValueError('Evaluation already started')
        self.evaluator.reset_episode()
        self.evaluation_active = True
        self.elapsed = 0.
        return {'status': 'evaluation_started'}

    def state(self):
        r, s = self.robot, self.session
        array = lambda x: x[0].detach().cpu().tolist()
        return {'hand_position_world_m': array(r.data.body_pos_w[:, s.ee_body_id]),
                'hand_quat_wxyz': array(r.data.body_quat_w[:, s.ee_body_id]),
                'joint_position_rad': array(r.data.joint_pos[:, s.arm_joint_ids]),
                'finger_position_m': array(r.data.joint_pos[:, s.gripper_joint_ids]),
                'elapsed_sim_s': self.elapsed}

    def observe(self):
        import numpy as np
        from PIL import Image
        self.sim.render()
        import omni.usd
        from pxr import UsdGeom, Usd
        stage = omni.usd.get_context().get_stage()
        rendered_pos, _ = self.hand_view.get_world_poses(usd=False)
        usd_hand = rendered_pos[0].detach().cpu().numpy()
        physics_hand = np.array(self.state()['hand_position_world_m'])
        if np.linalg.norm(usd_hand - physics_hand) > .005:
            raise RuntimeError(f'Rendered robot transform is not synchronized with physics: usd={usd_hand.tolist()}, sensor={physics_hand.tolist()}')
        name = f'obs_{len(self.obs_ids):04}'
        directory = self.path / 'observations' / name
        directory.mkdir()
        cameras = {}
        for key, sensor in self.cameras.items():
            sensor.update(self.dt, force_recompute=True)
            d = sensor.data
            arr = lambda x: x[0].detach().cpu().numpy().copy()
            rgb = arr(d.output['rgb'])[..., :3]
            depth = arr(d.output['distance_to_image_plane']).squeeze(-1)
            if rgb.shape != (640, 640, 3) or rgb.std() < 1 or not np.isfinite(depth).any():
                raise RuntimeError(f'Invalid camera frame: {key}')
            Image.fromarray(rgb.astype(np.uint8)).save(directory / f'{key}.png')
            np.save(directory / f'{key}_depth.npy', depth)
            # Camera's default pose reader uses USD, which is stale with GPU
            # physics. Read the live Fabric transform, then convert GL -> ROS
            # by quaternion multiplication (avoids matrix conversion NaNs).
            camera_pos, camera_quat = self.camera_views[key].get_world_poses(usd=False)
            q = arr(camera_quat)
            q = q / np.linalg.norm(q)
            w, x, y, z = map(float, q)
            optical_q = [-x, w, z, -y]  # q_GL * (0,1,0,0)
            cameras[key] = {'rgb': str(directory / f'{key}.png'),
                'depth_m': str(directory / f'{key}_depth.npy'),
                'K': arr(d.intrinsic_matrices).tolist(),
                'position_world_m': arr(camera_pos).tolist(),
                'quat_world_from_optical_wxyz': optical_q,
                'depth_convention': 'optical_z_m', 'axes': 'right_down_forward'}
        result = {'measurement_id': name, 'robot': self.state(), 'cameras': cameras}
        self.obs_ids.add(name)
        # Reject invalid calibration/state explicitly rather than serializing NaN.
        def check(value, key='observation'):
            if isinstance(value, dict):
                for k, v in value.items():
                    check(v, key + '.' + k)
            elif isinstance(value, list):
                for i, v in enumerate(value):
                    check(v, key + f'[{i}]')
            elif isinstance(value, float) and not math.isfinite(value):
                raise RuntimeError(f'Nonfinite sensor/state value: {key}')
        check(result)
        write_json(directory / 'observation.json', result)
        return result

    def step(self, n):
        s, r, t = self.session, self.robot, self.torch
        for _ in range(n):
            if self.evaluation_active and self.elapsed + self.dt > self.task.tube_eval.timeout_seconds + 1e-8:
                raise TimeoutError('Episode simulation time limit reached')
            self.ik.set_command(t.cat([self.target_pos, self.target_quat], dim=-1))
            jac_id = s.ee_body_id - 1 if r.is_fixed_base else s.ee_body_id
            jac = r.root_physx_view.get_jacobians()[:, jac_id, :, s.arm_joint_ids]
            # PhysX Jacobians are expressed in world coordinates; current and
            # desired poses also use world coordinates (no mixed frames).
            q = self.ik.compute(r.data.body_pos_w[:, s.ee_body_id],
                 r.data.body_quat_w[:, s.ee_body_id], jac, r.data.joint_pos[:, s.arm_joint_ids])
            limits = r.data.soft_joint_pos_limits[:, s.arm_joint_ids]
            q = t.maximum(t.minimum(q, limits[..., 1]), limits[..., 0])
            r.set_joint_position_target(q, joint_ids=s.arm_joint_ids)
            r.set_joint_position_target(self.grip, joint_ids=s.gripper_joint_ids)
            r.write_data_to_sim()
            self.sim.step(render=True)
            r.update(self.dt)
            if self.evaluation_active:
                self.elapsed += self.dt
                self.evaluator.update(self.dt)

    def dispatch(self, op, args):
        if op == 'observe':
            return self.observe()
        if op == 'start_evaluation':
            return self.start_evaluation()
        if op == 'finish':
            self.closed = True
            if not self.evaluation_active:
                return {'status': 'closed_without_evaluation'}
            result = asdict(self.evaluator.finalize())
            result.update(elapsed_sim_s=self.elapsed, actions=self.actions, action_error=self.action_error)
            if self.action_error:
                result.update(success=False, reason='execution_error')
            write_json(self.path / 'private/evaluation.json', result)
            return {k: result[k] for k in ['success', 'reason']}
        if args.get('measurement_id') not in self.obs_ids:
            raise ValueError('Action requires a measurement_id from this episode')
        if self.actions >= 200:
            raise ValueError('Action budget exceeded')
        self.actions += 1
        if op == 'move_relative':
            v = vector3(args['xyz_m'], .10)
            speed = float(args.get('speed_m_s', .15))
            if not math.isfinite(speed) or not .01 <= speed <= .25:
                raise ValueError('Speed must be 0.01..0.25 m/s')
            t = self.torch
            current = self.robot.data.body_pos_w[:, self.session.ee_body_id].clone()
            # Bound each physical command, interpolate instead of teleporting.
            n = max(1, math.ceil(float((v*v).sum())**.5 / speed / self.dt))
            delta = t.tensor(v, dtype=t.float32, device=self.sim.device).reshape(1, 3)
            for i in range(n):
                self.target_pos = current + delta * ((i+1)/n)
                self.step(1)
            for _ in range(20):
                self.step(1)
                if float(t.linalg.vector_norm(self.robot.data.body_pos_w[:, self.session.ee_body_id]-self.target_pos)) < .006:
                    break
            error = float(t.linalg.vector_norm(self.robot.data.body_pos_w[:, self.session.ee_body_id]-self.target_pos))
            if error > .015:
                raise RuntimeError(f'Position tracking error {error:.4f}m exceeds 0.015m')
        elif op == 'rotate_tool':
            from isaaclab.utils.math import quat_from_angle_axis, quat_mul
            t = self.torch
            v = vector3(args['rotation_vector_rad'], .35)
            angle = float((v*v).sum())**.5
            if angle > 1e-8:
                axis = t.tensor(v/angle, dtype=t.float32, device=self.sim.device).reshape(1, 3)
                self.target_quat = quat_mul(quat_from_angle_axis(t.tensor([angle], device=self.sim.device), axis), self.target_quat)
            self.step(15)
        elif op in ['open_gripper', 'close_gripper']:
            spec = self.session.robot_spec
            values = (spec.gripper_open_positions if op == 'open_gripper' else spec.gripper_close_positions)(len(self.session.gripper_joint_ids))
            self.grip = self.torch.tensor([values], device=self.sim.device)
            self.step(24)
        elif op == 'hold':
            seconds = float(args['seconds'])
            if not math.isfinite(seconds) or not 0 <= seconds <= 2:
                raise ValueError('Hold must be 0..2 seconds')
            self.step(math.ceil(seconds/self.dt))
        else:
            raise ValueError(f'Unknown operation: {op}')
        return {'status': 'executed', 'robot': self.state()}

    def serve(self):
        last = time.monotonic()
        while not self.closed:
            requests = sorted((self.path / 'requests').glob('*.json'), key=lambda p: p.stat().st_mtime_ns)
            if not requests:
                if time.monotonic() - last > 900:
                    raise TimeoutError('No controller requests for 900 seconds')
                time.sleep(.02)
                continue
            for path in requests:
                start = time.monotonic()
                request = json.loads(path.read_text())
                try:
                    result = self.dispatch(request['op'], request.get('args', {}))
                    response = {'result': result}
                except Exception as exc:
                    self.action_error = True
                    response = {'error': f'{type(exc).__name__}: {exc}'}
                    traceback.print_exc()
                event = {**request, **response, 'wall_seconds': time.monotonic()-start}
                with (self.path / 'trace.jsonl').open('a') as output:
                    output.write(json.dumps(event, allow_nan=False) + '\n')
                write_json(self.path / 'replies' / path.name, response)
                path.unlink()
                last = time.monotonic()
                if self.closed:
                    break


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True)
    parser.add_argument('--layout', default='dev_00')
    parser.add_argument('--layouts', required=True)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args)
    launcher = AppLauncher(args)
    try:
        Bridge(args).serve()
    except Exception as exc:
        write_json(Path(args.run) / 'startup_or_server_error.json', {'error': str(exc), 'traceback': traceback.format_exc()})
        raise
    finally:
        launcher.app.close(wait_for_replicator=False)


if __name__ == '__main__':
    main()
