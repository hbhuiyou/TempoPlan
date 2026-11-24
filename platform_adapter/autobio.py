"""AutoBio bridge. No task joint state is exposed through public observations."""
import os
import sys
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
sys.dont_write_bytecode = True
import mujoco
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from robot_base.adapter import ArmState, MotionLimitError
from robot_base.geometry import quaternion, rotation

AUTOBIO = Path('/root/AutoBio/autobio')


class AutoBioAdapter:
    camera_views = ('table_cam_left', 'table_cam_front', '/ur:wrist_cam')

    def __init__(self):
        # AutoBio loads its native plugin relative to cwd at import time.
        previous = Path.cwd()
        sys.path.insert(0, str(AUTOBIO))
        try:
            os.chdir(AUTOBIO)
            from task import create_task
            self.task = create_task('thermal_cycler_open')
        finally:
            os.chdir(previous)
        self.model, self.data = self.task.model, self.task.data
        self.arm = self.task.arm
        self.dt = .01
        self.substeps = round(self.dt / self.task.dt)
        self.joints = np.arange(self.arm.jnt_adr, self.arm.jnt_adr + 6)
        self.dofs = self.model.jnt_dofadr[[self.model.joint('/ur:' + n).id for n in
            ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3')]]
        self.renderer = mujoco.Renderer(self.model, 480, 640)
        self.directory = None
        self.frame = 0
        self.deadline = None

    def reset(self, layout_id, episode_directory):
        self.directory = Path(episode_directory).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.frame = 0
        self.task.reset(int(layout_id.split('_')[-1]))
        mujoco.mj_forward(self.model, self.data)
        self.deadline = float(self.task.time_limit)

    def sim_time_s(self):
        return float(self.data.time)

    def task_deadline_s(self, layout_id):
        """Read the platform's original task duration for this layout."""
        return float(self.task.time_limit)

    def read_state(self):
        p = self.arm.get_site_pose(self.data)
        opening = 1 - float(self.data.qpos[self.arm.gripper_jnt_adr]) / .75480517
        return ArmState(p.pos.copy(), p.quat.copy(),
                        float(np.max(np.abs(self.data.qvel[self.dofs])) / 3.14), (opening,))

    def _physics(self, *, deadline=None):
        next_time = self.data.time + self.task.dt
        if ((self.deadline is not None and next_time > self.deadline + 1e-8)
                or (deadline is not None and next_time > deadline + 1e-8)):
            raise MotionLimitError('episode simulation deadline')
        self.task.step()
        if not np.isfinite(self.data.qpos).all():
            raise MotionLimitError('nonfinite simulator state')
        if np.max(np.abs(self.data.qvel[self.dofs])) > 3.14:
            raise MotionLimitError('UR5e joint velocity exceeds 3.14 rad/s')

    def step(self, command):
        target = np.asarray(command.ee_position_world_m)
        if not (-.9 < target[0] < .9 and -.9 < target[1] < .9 and .83 < target[2] < 1.9):
            raise MotionLimitError('TCP workspace limit')
        # Damped resolved-rate Cartesian servo; targets remain those issued by Base.
        jp, jr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        mujoco.mj_jacSite(self.model, self.data, jp, jr, self.arm.site_id)
        state = self.read_state()
        err = np.r_[target - state.ee_position_world_m,
                    Rotation.from_matrix(rotation(command.ee_quaternion_wxyz) @
                                         rotation(state.ee_quaternion_wxyz).T).as_rotvec()]
        jac = np.vstack((jp[:, self.dofs], jr[:, self.dofs]))
        delta = jac.T @ np.linalg.solve(jac @ jac.T + np.eye(6) * 1e-5, err)
        delta = np.clip(delta, -.035, .035)
        goal = self.data.qpos[self.joints] + delta
        self.data.ctrl[list(self.arm.act_span)] = goal
        for _ in range(self.substeps):
            self._physics()

    def stop_motion(self):
        self.data.ctrl[list(self.arm.act_span)] = self.data.qpos[self.joints]

    def set_gripper(self, *, closed, remaining_sim_s=None):
        self.set_gripper_opening(0.0 if closed else 1.0, remaining_sim_s=remaining_sim_s)

    def set_gripper_opening(self, opening, *, remaining_sim_s=None):
        if not 0 <= opening <= 1:
            raise ValueError('Normalized gripper opening must lie in [0,1]')
        deadline = self.sim_time_s() + remaining_sim_s if remaining_sim_s is not None else None
        self.data.ctrl[self.arm.gripper_id] = 240 * (1 - opening)
        for _ in range(300):
            self._physics(deadline=deadline)
        if opening == 1:
            for _ in range(450):
                if self.read_state().gripper_opening[0] >= .98:
                    return
                self._physics(deadline=deadline)
            raise MotionLimitError('Full gripper release did not reach measured 98% opening')

    def capture(self, views):
        result = {}
        for view in views:
            self.renderer.update_scene(self.data, camera=view)
            rgb = self.renderer.render().copy()
            self.renderer.enable_depth_rendering()
            depth = self.renderer.render().copy()
            self.renderer.disable_depth_rendering()
            name = f'{self.frame:05d}_{view.replace("/", "").replace(":", "_")}'
            rgbpath, depthpath = self.directory / (name + '.png'), self.directory / (name + '.npy')
            Image.fromarray(rgb).save(rgbpath)
            np.save(depthpath, depth)
            cid = self.model.camera(view).id
            focal = 240 / np.tan(np.deg2rad(self.model.cam_fovy[cid]) / 2)
            optical = self.data.cam_xmat[cid].reshape(3, 3) @ np.diag([1, -1, -1])
            result[view] = dict(rgb=str(rgbpath), depth_m=str(depthpath),
                K=[[focal, 0, 319.5], [0, focal, 239.5], [0, 0, 1]],
                position_world_m=self.data.cam_xpos[cid].tolist(),
                quat_world_from_optical_wxyz=quaternion(optical))
        self.frame += 1
        return result

    def evaluate(self):
        inst = self.task.instrument
        angles = self.data.qpos[[inst.lid_qposadr, inst.lever_qposadr]].tolist()
        passed = bool(self.task.check())
        return dict(passed=passed, reason='original task check passed' if passed else 'lid or lever outside original tolerance',
                    private_angles_rad=angles, sim_time_s=self.sim_time_s())

    def close(self):
        self.renderer.close()


from robot_base.controller import ContinuousController


class AutoBioController(ContinuousController):
    """Expose measured partial gripper opening through the Base session boundary."""

    def capabilities(self):
        result = super().capabilities()
        result['actions'].append('set_gripper_opening')
        return result

    def set_gripper_opening(self, opening):
        self.adapter.set_gripper_opening(opening)
        return {'normalized_opening_per_joint': list(self.adapter.read_state().gripper_opening)}
