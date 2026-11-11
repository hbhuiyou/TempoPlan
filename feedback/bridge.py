"""Same physics and micro-controller for all three camera schedules."""
import argparse
from pathlib import Path
import numpy as np
from PIL import Image
from ablation.bridge import Bridge
from ablation.io import write_json
from cap.equipment import add_pipette
from staged.bridge import needs_micro_settle

MODES = ('fixed', 'all', 'adaptive')


def allowed_views(mode, wrist_enabled):
    if mode not in MODES:
        raise ValueError('Unknown camera condition')
    return ['top', 'main'] + (['wrist'] if mode == 'all' or wrist_enabled else [])


class FeedbackBridge(Bridge):
    def __init__(self, args):
        self.mode = args.mode
        self.coarse_done = False
        self.wrist_enabled = args.mode == 'all'
        super().__init__(args)

    def capture(self, geometry=False, internal=False):
        if geometry and self.coarse_done:
            raise ValueError('Geometry only for the common initial coarse estimate')
        # Internal IK observations expose proprioception only, no unused images.
        if internal:
            mid = f'obs_{len(self.obs_ids):04}'
            self.obs_ids.add(mid)
            return {'measurement_id': mid, 'robot': self.state(), 'internal': True}
        self.sim.render()
        position, _ = self.hand_view.get_world_poses(usd=False)
        if np.linalg.norm(position[0].detach().cpu().numpy()-self.state()['hand_position_world_m']) > .005:
            raise RuntimeError('Rendered hand out of sync')
        mid = f'obs_{len(self.obs_ids):04}'
        folder = self.path/'observations'/mid
        folder.mkdir()
        cameras = {}
        for key in allowed_views(self.mode, self.wrist_enabled):
            sensor = self.cameras[key]
            sensor.update(self.dt, force_recompute=True)
            data = sensor.data
            rgb = data.output['rgb'][0].detach().cpu().numpy()[..., :3].copy()
            if rgb.shape != (640, 640, 3) or rgb.std() < 1:
                raise RuntimeError('Invalid RGB image')
            Image.fromarray(rgb.astype(np.uint8)).save(folder/f'{key}.png')
            camera = {'rgb': str(folder/f'{key}.png')}
            if geometry and key == 'top':
                depth = data.output['distance_to_image_plane'][0].detach().cpu().numpy().squeeze(-1).copy()
                np.save(folder/'top_depth.npy', depth)
                p, q = self.camera_views[key].get_world_poses(usd=False)
                quat = q[0].detach().cpu().numpy()
                w, x, y, z = map(float, quat/np.linalg.norm(quat))
                camera.update(depth_m=str(folder/'top_depth.npy'),
                              K=data.intrinsic_matrices[0].detach().cpu().tolist(),
                              position_world_m=p[0].detach().cpu().tolist(),
                              quat_world_from_optical_wxyz=[-x, w, z, -y],
                              depth_convention='optical_z_m', axes='right_down_forward')
            cameras[key] = camera
        result = {'measurement_id': mid, 'robot': self.state(), 'cameras': cameras,
                  'coarse_done': self.coarse_done, 'wrist_enabled': self.wrist_enabled,
                  'phase': 'feedback' if self.coarse_done else 'coarse'}
        self.obs_ids.add(mid)
        write_json(folder/'observation.json', result)
        return result

    def dispatch(self, op, args):
        if op == 'observe':
            return self.capture(bool(args.get('geometry', False)), bool(args.get('internal', False)))
        if op in {'coarse_complete', 'enable_wrist'}:
            if args.get('measurement_id') not in self.obs_ids:
                raise ValueError('Transition requires an actual observation')
            if op == 'coarse_complete':
                if self.coarse_done:
                    raise ValueError('Coarse approach runs once')
                self.coarse_done = True
            else:
                if self.mode != 'adaptive' or not self.coarse_done or self.wrist_enabled:
                    raise ValueError('Only adaptive condition can enable wrist after coarse approach')
                if not str(args.get('visual_reason', '')).strip():
                    raise ValueError('Visual reason required')
                self.wrist_enabled = True
            return {'coarse_done': self.coarse_done, 'wrist_enabled': self.wrist_enabled}
        if (op == 'move_relative' and self.coarse_done and
                needs_micro_settle(args['xyz_m'], float(self.grip.min()) > .035)):
            result = super().dispatch(op, args)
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
    parser.add_argument('--mode', choices=MODES, required=True)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args)
    launcher = AppLauncher(args)
    try:
        FeedbackBridge(args).serve()
    finally:
        launcher.app.close(wait_for_replicator=False)


if __name__ == '__main__':
    main()
