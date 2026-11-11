"""Original physics/evaluator; selected RGB views and no wrist pose query.

Only fixed cameras can expose calibration/depth, and only before handoff.
The wrist camera world transform is never explicitly read by this bridge.
"""
import argparse
import math
import sys
from pathlib import Path
import numpy as np
from PIL import Image
from ablation.bridge import Bridge
from ablation.io import write_json
from cap.equipment import add_pipette

sys.dont_write_bytecode = True


def validate_views(phase, views, geometry):
    if not views or len(set(views)) != len(views) or not set(views) <= {'top', 'main', 'wrist'}:
        raise ValueError('Select a nonempty unique camera subset')
    if phase == 'fixed' and 'wrist' in views:
        raise ValueError('Wrist requires an explicit image-reviewed handoff')
    if geometry and (phase != 'fixed' or 'wrist' in views):
        raise ValueError('Geometry is restricted to fixed cameras before handoff')


def needs_micro_settle(delta, gripper_open):
    delta = np.asarray(delta, dtype=float)
    return bool(gripper_open and abs(delta[2]) < 1e-8 and
                1e-8 < np.linalg.norm(delta[:2]) <= .006+1e-9)


class StagedBridge(Bridge):
    def __init__(self, args):
        self.phase = 'fixed'
        super().__init__(args)

    def observe_selected(self, views, geometry=False):
        validate_views(self.phase, views, geometry)
        self.sim.render()
        rendered, _ = self.hand_view.get_world_poses(usd=False)
        if np.linalg.norm(rendered[0].detach().cpu().numpy()-self.state()['hand_position_world_m']) > .005:
            raise RuntimeError('Rendered hand is not synchronized with robot state')
        mid = f'obs_{len(self.obs_ids):04}'
        folder = self.path/'observations'/mid
        folder.mkdir()
        cameras = {}
        for key in views:
            sensor = self.cameras[key]
            sensor.update(self.dt, force_recompute=True)
            data = sensor.data
            rgb = data.output['rgb'][0].detach().cpu().numpy()[..., :3].copy()
            if rgb.shape != (640, 640, 3) or rgb.std() < 1:
                raise RuntimeError(f'Invalid RGB frame: {key}')
            Image.fromarray(rgb.astype(np.uint8)).save(folder/f'{key}.png')
            camera = {'rgb': str(folder/f'{key}.png')}
            if geometry:
                # validate_views forbids wrist here. No wrist extrinsic,
                # intrinsic or depth is read, saved, or returned.
                assert key in {'top', 'main'}
                depth = data.output['distance_to_image_plane'][0].detach().cpu().numpy().squeeze(-1).copy()
                np.save(folder/f'{key}_depth.npy', depth)
                position, quat = self.camera_views[key].get_world_poses(usd=False)
                q = quat[0].detach().cpu().numpy()
                q = q/np.linalg.norm(q)
                w, x, y, z = map(float, q)
                camera.update(depth_m=str(folder/f'{key}_depth.npy'),
                              K=data.intrinsic_matrices[0].detach().cpu().tolist(),
                              position_world_m=position[0].detach().cpu().tolist(),
                              quat_world_from_optical_wxyz=[-x, w, z, -y],
                              depth_convention='optical_z_m', axes='right_down_forward')
            cameras[key] = camera
        observation = {'measurement_id': mid, 'phase': self.phase, 'robot': self.state(), 'cameras': cameras}
        write_json(folder/'observation.json', observation)
        self.obs_ids.add(mid)
        return observation

    def dispatch(self, op, args):
        if op == 'observe':
            return self.observe_selected(args.get('views', ['top', 'main']), bool(args.get('geometry', False)))
        if op == 'enable_wrist':
            if self.phase != 'fixed' or args.get('measurement_id') not in self.obs_ids:
                raise ValueError('Handoff requires a fixed-camera observation from this episode')
            if not str(args.get('visual_reason', '')).strip():
                raise ValueError('Handoff requires the model visual reason')
            self.phase = 'fine'
            return {'phase': self.phase, 'wrist_enabled': True}
        if (op == 'move_relative' and self.phase == 'fine' and
                needs_micro_settle(args['xyz_m'], float(self.grip.min()) > .035)):
            result = super().dispatch(op, args)
            # The inherited 6 mm early-stop tolerance is larger than a
            # typical fine command. Wait for the same IK target, using only
            # proprioception, before returning its image feedback.
            for _ in range(24):
                error = float(self.torch.linalg.vector_norm(
                    self.robot.data.body_pos_w[:, self.session.ee_body_id]-self.target_pos))
                if error <= .0008:
                    break
                self.step(1)
            error = float(self.torch.linalg.vector_norm(
                self.robot.data.body_pos_w[:, self.session.ee_body_id]-self.target_pos))
            if error > .0015:
                raise RuntimeError(f'Fine motion did not settle within 1.5 mm: {error:.6f}m')
            return {**result, 'robot': self.state(), 'fine_target_error_m': error}
        return super().dispatch(op, args)


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True)
    parser.add_argument('--layout', required=True)
    parser.add_argument('--layouts', required=True)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args)
    launcher = AppLauncher(args)
    try:
        StagedBridge(args).serve()
    finally:
        launcher.app.close(wait_for_replicator=False)


if __name__ == '__main__':
    main()
