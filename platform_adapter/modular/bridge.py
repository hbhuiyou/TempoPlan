"""Task-selected simulation, original evaluators, RGB-D only for fixed cameras.

No task-specific target pose or object truth is exposed to the skill program.
Official virtual-button mechanics belong to the environment, not the agent.
"""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import numpy as np
from PIL import Image
from platform_adapter.ablation.bridge import Bridge
from platform_adapter.ablation.io import write_json
from platform_adapter.modular.metrics import finite_metrics
from platform_adapter.modular.impedance import arm_damping_mode
from platform_adapter.modular.trajectory import transit_profile
from platform_adapter.cap.equipment import ROOT, add_pipette
from platform_adapter.cap.geometry import vector3


class TaskBridge(Bridge):
    def __init__(self, args):
        import torch
        from Data.task_registry import get_task_preset, get_task_timeout_seconds
        from Data.Evaluation.task_success_evaluator import build_task_evaluator, NoopEvaluator
        from Data.task_simulation_hooks import TaskSimulationHooks
        from Data.DomainRandomization.scene_randomizer import RecordedSceneRandomization
        from Server.isaaclab_env_module import create_robot_simulation_session
        from isaaclab.sensors import Camera, CameraCfg
        from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
        self.torch = torch
        self.task = get_task_preset(args.task)
        if self.task.robot_id != 'franka_panda':
            raise ValueError('This hardware adapter currently validates Franka Panda only')
        self.timeout = get_task_timeout_seconds(self.task)
        self.path = Path(args.run).resolve()
        if not self.path.is_relative_to(ROOT):
            raise ValueError('Output must stay in Coding Agent')
        if (self.path/'ready.json').exists():
            raise FileExistsError('Do not overwrite an episode')
        config = Path(args.layouts).resolve()
        if not config.is_relative_to(ROOT):
            raise ValueError('Layouts must stay in project')
        row = next(p for p in json.loads(config.read_text())['placements'] if p['id']==args.layout and p['task']==args.task)
        for name in ['requests', 'replies', 'observations', 'private']:
            (self.path/name).mkdir(parents=True, exist_ok=True)
        write_json(self.path/'private/layout.json', row)
        self.session = s = create_robot_simulation_session(self.task, camera_width=640, camera_height=640,
            sim_dt=1/60, create_sensor_cameras=False, enable_sensor_capture=True,
            domain_randomization_enabled=True, use_fabric=True)
        s.scene_randomizer.prepare_recorded_scene_reset(RecordedSceneRandomization(row['group_offsets']))
        self.sim, self.robot = s.sim, s.robot
        self.dt = float(self.sim.cfg.dt)
        self.sim.reset(); self.robot.reset()
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos, self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos)
        self.robot.write_data_to_sim(); self.robot.update(self.dt)
        self.cameras = {}
        for spec in s.camera_specs:
            self.cameras[spec.name] = Camera(CameraCfg(prim_path=spec.prim_path, update_period=0,
                width=640, height=640, data_types=['rgb','distance_to_image_plane'], spawn=None))
        self.hooks = TaskSimulationHooks(self.task, s)
        self.evaluator = None if self.hooks.handles_open_lid else build_task_evaluator(self.task, self.sim.device)
        if isinstance(self.evaluator, NoopEvaluator):
            raise ValueError('Task has no independent evaluator; refuse to fabricate success')
        # Pose accessors must subscribe before timeline reset.
        self.evaluation_active = False
        self.hooks.reset_episode()
        self.sim.reset(); self.robot.update(self.dt)
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos, self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos)
        self.robot.write_data_to_sim()
        for _ in range(20):
            self.sim.step(render=True); self.robot.update(self.dt)
        self.hooks.after_episode_reset()
        if self.evaluator is not None:self.evaluator.reset_episode()
        self.elapsed = 0.
        self.target_pos = self.robot.data.body_pos_w[:, s.ee_body_id].clone()
        self.target_quat = self.robot.data.body_quat_w[:, s.ee_body_id].clone()
        self.grip = self.robot.data.joint_pos[:, s.gripper_joint_ids].clone()
        self.ik = DifferentialIKController(DifferentialIKControllerCfg(command_type='pose', ik_method='dls',
            ik_params={'lambda_val':.05}), 1, self.sim.device)
        self.obs_ids = set(); self.closed = False; self.actions = 0; self.action_error = False
        self.wrist_enabled = False
        self.commanded_force = None
        self.commanded_velocity = None
        from isaacsim.core.prims import XFormPrim
        ee_name = self.robot.body_names[s.ee_body_id]
        self.hand_view = XFormPrim(self.task.robot_prim_path+'/'+ee_name,
            name='modular_hand_render_check', reset_xform_properties=False)
        self.camera_views = {spec.name:XFormPrim(spec.prim_path,name='modular_'+spec.name,
            reset_xform_properties=False) for spec in s.camera_specs}
        write_json(self.path/'ready.json', {'task':args.task, 'pid':__import__('os').getpid(),
                   'robot':self.task.robot_id,'timeout_sim_s':self.timeout})

    def observe_selected(self, views, geometry):
        if not views or len(set(views))!=len(views) or not set(views)<={'top','main','wrist'}:
            raise ValueError('Invalid views')
        if 'wrist' in views and (not self.wrist_enabled or geometry):
            raise ValueError('Enable wrist explicitly; wrist observation is RGB-only')
        self.sim.render()
        position,_ = self.hand_view.get_world_poses(usd=False)
        if np.linalg.norm(position[0].detach().cpu().numpy()-self.state()['hand_position_world_m'])>.005:
            raise RuntimeError('Rendered hand out of sync')
        mid = f'obs_{len(self.obs_ids):04}'
        folder = self.path/'observations'/mid; folder.mkdir()
        cameras = {}
        for key in views:
            sensor=self.cameras[key]; sensor.update(self.dt,force_recompute=True); data=sensor.data
            rgb=data.output['rgb'][0].detach().cpu().numpy()[...,:3].copy()
            if rgb.shape!=(640,640,3) or rgb.std()<1: raise RuntimeError('Invalid RGB image')
            Image.fromarray(rgb.astype(np.uint8)).save(folder/f'{key}.png')
            camera={'rgb':str(folder/f'{key}.png')}
            if geometry:
                assert key in {'top','main'}
                depth=data.output['distance_to_image_plane'][0].detach().cpu().numpy().squeeze(-1).copy()
                np.save(folder/f'{key}_depth.npy',depth)
                p,q=self.camera_views[key].get_world_poses(usd=False)
                quat=q[0].detach().cpu().numpy(); w,x,y,z=map(float,quat/np.linalg.norm(quat))
                camera.update(depth_m=str(folder/f'{key}_depth.npy'),
                    K=data.intrinsic_matrices[0].detach().cpu().tolist(),
                    position_world_m=p[0].detach().cpu().tolist(),
                    quat_world_from_optical_wxyz=[-x,w,z,-y],depth_convention='optical_z_m')
            cameras[key]=camera
        observation={'measurement_id':mid,'robot':self.state(),'cameras':cameras}
        self.obs_ids.add(mid);write_json(folder/'observation.json',observation)
        return observation

    def dispatch(self, op, args):
        if op=='move_continuous':
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
            if self.actions>=200:raise ValueError('Action budget exceeded')
            delta=vector3(args['xyz_m'],.8);speed=float(args.get('speed_m_s',.25))
            if not math.isfinite(speed) or not .01<=speed<=.25:raise ValueError('Invalid transit speed')
            self.actions+=1;t=self.torch;body=self.session.ee_body_id
            start=self.robot.data.body_pos_w[:,body].clone()
            displacement=t.tensor(delta,dtype=t.float32,device=self.sim.device).reshape(1,3)
            distance=float(np.linalg.norm(delta));profile=transit_profile(distance,speed,self.dt)
            maximum=0.;previous=0.;largest_step=0.
            try:
                for fraction,velocity in profile:
                    self.target_pos=start+displacement*fraction
                    self.commanded_velocity=displacement*(velocity/distance) if distance>1e-9 else displacement*0
                    largest_step=max(largest_step,(fraction-previous)*distance);previous=fraction
                    self.step(1)
                    error=float(t.linalg.vector_norm(self.robot.data.body_pos_w[:,body]-self.target_pos))
                    maximum=max(maximum,error)
                    if error>.04:raise RuntimeError(f'Transit tracking error {error:.4f}m exceeds .04m')
            finally:
                self.commanded_velocity=None;ids=self.session.arm_joint_ids
                self.robot.set_joint_velocity_target(t.zeros_like(self.robot.data.joint_pos[:,ids]),joint_ids=ids)
                self.robot.write_data_to_sim()
            for _ in range(20):
                self.step(1)
                error=float(t.linalg.vector_norm(self.robot.data.body_pos_w[:,body]-self.target_pos))
                if error<.006:break
            if error>.015:raise RuntimeError(f'Transit endpoint error {error:.4f}m exceeds .015m')
            return {'robot':self.state(),'maximum_tracking_error_m':maximum,'endpoint_error_m':error,
                    'maximum_command_step_m':largest_step}
        if op=='force_push':
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
            if self.actions>=200:raise ValueError('Action budget exceeded')
            direction=vector3(args['direction'],2.);norm=float(np.linalg.norm(direction))
            force=float(args['force_n']);travel=float(args['travel_m']);seconds=float(args['seconds'])
            if norm<1e-6 or not all(map(math.isfinite,[force,travel,seconds])):raise ValueError('Invalid force request')
            if not 1<=force<=35 or not .005<=travel<=.20 or not .05<=seconds<=2:raise ValueError('Force bounds exceeded')
            self.actions+=1;t=self.torch;body=self.session.ee_body_id
            unit=t.tensor(direction/norm,dtype=t.float32,device=self.sim.device).reshape(1,3)
            start=self.robot.data.body_pos_w[:,body].clone();self.commanded_force=unit*force
            try:
                with arm_damping_mode(self.robot,self.session.arm_joint_ids,5.) as previous_damping:
                    for _ in range(math.ceil(seconds/self.dt)):
                        current=self.robot.data.body_pos_w[:,body].clone()
                        if float(t.linalg.vector_norm(current-start))>=travel:break
                        # Force along the requested axis; hold the two
                        # perpendicular coordinates using proprioception.
                        axial=((current-start)*unit).sum(dim=-1,keepdim=True)*unit
                        self.target_pos=start+axial
                        self.step(1)
            finally:
                self.commanded_force=None
                ids=self.session.arm_joint_ids
                self.robot.set_joint_effort_target(t.zeros_like(self.robot.data.joint_pos[:,ids]),joint_ids=ids)
                self.target_pos=self.robot.data.body_pos_w[:,body].clone()
                self.robot.write_data_to_sim()
            actual=self.robot.data.body_pos_w[:,body]-start
            perpendicular=actual-(actual*unit).sum(dim=-1,keepdim=True)*unit
            return {'achieved_delta_m':actual[0].detach().cpu().tolist(),
                    'perpendicular_position_error_m':float(t.linalg.vector_norm(perpendicular)),
                    'commanded_force_n':force,'joint_feedforward_limit_nm':self.force_torque_limits.detach().cpu().tolist(),
                    'force_mode_arm_damping':5.,'previous_arm_damping':previous_damping.detach().cpu().tolist(),
                    'arm_damping_restored':True,
                    'measured_contact_force_n':None,'contact_confirmed':False,'robot':self.state()}
        if op=='push_relative':
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
            if self.actions>=200:raise ValueError('Action budget exceeded')
            delta=vector3(args['xyz_m'],.10);speed=float(args.get('speed_m_s',.05))
            lead=float(args.get('tracking_lead_m',.015))
            if not math.isfinite(lead) or not .004<=lead<=.02:raise ValueError('Push lead must be .004..02m')
            if not math.isfinite(speed) or not .01<=speed<=.08:raise ValueError('Push speed must be .01..08')
            self.actions+=1
            t=self.torch;body=self.session.ee_body_id
            start=self.robot.data.body_pos_w[:,body].clone()
            end=start+t.tensor(delta,dtype=t.float32,device=self.sim.device).reshape(1,3)
            self.target_pos=start.clone();checkpoint=start.clone();stalled=0
            remaining=0.
            for i in range(math.ceil((float(np.linalg.norm(delta))/speed+1.)/self.dt)):
                current=self.robot.data.body_pos_w[:,body].clone()
                remaining=float(t.linalg.vector_norm(end-current))
                if remaining<.005:break
                tracking=float(t.linalg.vector_norm(self.target_pos-current))
                if tracking>.04:raise RuntimeError('Push tracking instability exceeds .04m')
                # Bound position-command lead; do not keep accumulating a
                # penetrating command when the robot is obstructed.
                if tracking<lead:
                    difference=end-self.target_pos;distance=float(t.linalg.vector_norm(difference))
                    if distance>1e-8:self.target_pos+=difference*min(1.,speed*self.dt/distance)
                self.step(1)
                if (i+1)%30==0:
                    progress=float(t.linalg.vector_norm(self.robot.data.body_pos_w[:,body]-checkpoint))
                    stalled=stalled+1 if progress<.001 else 0
                    checkpoint=self.robot.data.body_pos_w[:,body].clone()
                    if stalled>=2:break
            actual=self.robot.data.body_pos_w[:,body]-start
            completed=float(t.linalg.vector_norm(end-self.robot.data.body_pos_w[:,body]))<.008
            return {'completed':completed,'requested_delta_m':delta.tolist(),
                    'achieved_delta_m':actual[0].detach().cpu().tolist(),
                    'contact_confirmed':False,'robot':self.state()}
        if op=='start_evaluation':
            if self.evaluation_active:raise ValueError('Evaluation already started')
            if self.evaluator is not None:self.evaluator.reset_episode()
            self.evaluation_active=True;self.elapsed=0.
            return {'status':'evaluation_started'}
        if op=='observe':
            return self.observe_selected(args.get('views',['top','main']), bool(args.get('geometry',True)))
        if op=='state':
            return self.state()
        if op=='enable_wrist':
            if args.get('measurement_id') not in self.obs_ids or not args.get('visual_reason'):
                raise ValueError('Actual visual review and reason required')
            self.wrist_enabled=True;return {'wrist_enabled':True}
        if op=='capabilities':
            return {'robot':self.task.robot_id,'instruction':self.task.language_instruction,
                    'timeout_sim_s':self.timeout,'frame':'world','units':'metres, radians, wxyz',
                    'tool_point_local_m':[0,0,.1034],
                    'actions':['move_relative','move_continuous','push_relative','force_push','rotate_tool','open_gripper','close_gripper','hold'],
                    'wrist_rgb_only':True}
        if op=='finish':
            self.closed=True
            if self.hooks.handles_open_lid:
                result=asdict(self.hooks.open_lid_eval_result())
            else:
                result=asdict(self.evaluator.finalize())
            result.update(elapsed_sim_s=self.elapsed,actions=self.actions,action_error=self.action_error,
                          task=self.task.task_id)
            if self.action_error:result.update(success=False,reason='execution_error')
            result=finite_metrics(result)
            write_json(self.path/'private/evaluation.json',result)
            return {key:result[key] for key in ['success','reason']}
        return super().dispatch(op,args)

    def step(self,n):
        s,r,t=self.session,self.robot,self.torch
        for _ in range(n):
            if self.evaluation_active and self.elapsed+self.dt>self.timeout+1e-8:
                raise TimeoutError('Original task simulation time limit reached')
            self.ik.set_command(t.cat([self.target_pos,self.target_quat],dim=-1))
            jid=s.ee_body_id-1 if r.is_fixed_base else s.ee_body_id
            jac=r.root_physx_view.get_jacobians()[:,jid,:,s.arm_joint_ids]
            q=self.ik.compute(r.data.body_pos_w[:,s.ee_body_id],r.data.body_quat_w[:,s.ee_body_id],
                jac,r.data.joint_pos[:,s.arm_joint_ids])
            limits=r.data.soft_joint_pos_limits[:,s.arm_joint_ids]
            q=t.maximum(t.minimum(q,limits[...,1]),limits[...,0])
            r.set_joint_position_target(q,joint_ids=s.arm_joint_ids)
            if self.commanded_velocity is not None:
                twist=t.cat([self.commanded_velocity,t.zeros_like(self.commanded_velocity)],dim=-1)
                identity=t.eye(6,device=self.sim.device).unsqueeze(0)
                solved=t.linalg.solve(t.bmm(jac,jac.transpose(1,2))+.05**2*identity,twist.unsqueeze(-1))
                qvel=t.bmm(jac.transpose(1,2),solved).squeeze(-1)
                vmax=t.minimum(r.data.joint_vel_limits[:,s.arm_joint_ids]*.5,t.full_like(qvel,1.5))
                r.set_joint_velocity_target(t.maximum(t.minimum(qvel,vmax),-vmax),joint_ids=s.arm_joint_ids)
            if self.commanded_force is not None:
                torque=t.bmm(jac[:,:3,:].transpose(1,2),self.commanded_force.unsqueeze(-1)).squeeze(-1)
                self.force_torque_limits=t.minimum(r.data.joint_effort_limits[:,s.arm_joint_ids]*.4,
                    t.full_like(torque,20.))
                torque=t.maximum(t.minimum(torque,self.force_torque_limits),-self.force_torque_limits)
                r.set_joint_effort_target(torque,joint_ids=s.arm_joint_ids)
            r.set_joint_position_target(self.grip,joint_ids=s.gripper_joint_ids)
            r.write_data_to_sim(); self.sim.step(render=True); r.update(self.dt)
            self.hooks.after_physics_step(self.dt)
            if self.evaluation_active:
                self.elapsed+=self.dt
                if self.evaluator is not None:self.evaluator.update(self.dt)


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    parser=argparse.ArgumentParser()
    for name in ['run','task','layout','layouts']: parser.add_argument('--'+name,required=True)
    AppLauncher.add_app_launcher_args(parser);args=parser.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args);launcher=AppLauncher(args)
    try:TaskBridge(args).serve()
    finally:launcher.app.close(wait_for_replicator=False)


if __name__=='__main__':main()
