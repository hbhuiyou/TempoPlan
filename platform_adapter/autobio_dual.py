"""Two Aloha arms in a shared AutoBio MuJoCo scene."""
import gzip
import os
import sys
from pathlib import Path

from .autobio import AUTOBIO

import mujoco
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from robot_base.adapter import ArmState, InfrastructureError, MotionLimitError
from robot_base.geometry import quaternion, rotation


class AlohaArmAdapter:
    """World-frame Cartesian commands for one position-actuated Aloha arm."""

    joint_speed_limit_rad_s = 2.0
    # Empty native finger meshes meet before the actuator's closed limit.
    empty_finger_reference_m = np.array([.00785, .00865])

    def __init__(self, scene, arm):
        self.scene, self.arm = scene, arm
        self.model, self.data = scene.model, scene.data
        self.dt = scene.dt
        self.actuators = np.asarray(arm.act_span)
        self.joints = self.model.actuator_trnid[self.actuators, 0]
        self.qpos = self.model.jnt_qposadr[self.joints]
        self.dofs = self.model.jnt_dofadr[self.joints]
        self.lower, self.upper = self.model.actuator_ctrlrange[self.actuators].T
        self.closed, self.open = self.model.actuator_ctrlrange[arm.gripper_id]
        self.finger_qpos = [
            self.model.joint(f"{arm.prefix}left/{finger}_finger").qposadr.item()
            for finger in ("left", "right")
        ]
        self.target = None

    def read_state(self):
        pose = self.arm.get_site_pose(self.data)
        openings = (self.data.qpos[self.finger_qpos] - self.empty_finger_reference_m) / (
            self.open - self.empty_finger_reference_m)
        return ArmState(
            pose.pos.copy(), pose.quat.copy(),
            float(np.max(np.abs(self.data.qvel[self.dofs])) / self.joint_speed_limit_rad_s),
            tuple(np.clip(openings, 0., 1.)),
        )

    def _servo(self, target, attitude, twist):
        jp, jr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        mujoco.mj_jacSite(self.model, self.data, jp, jr, self.arm.site_id)
        pose = self.arm.get_site_pose(self.data)
        error = np.r_[target - pose.pos, Rotation.from_matrix(attitude @ rotation(pose.quat).T).as_rotvec()]
        jacobian = np.vstack((jp[:, self.dofs], jr[:, self.dofs]))
        inverse = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + np.eye(6) * 1e-5, np.eye(6))
        # Compensate the damping of the native joint position drives when the goal moves.
        velocity = np.clip(inverse @ twist, -1.4, 1.4)
        compensation = self.model.dof_damping[self.dofs] / self.model.actuator_gainprm[self.actuators, 0]
        offset = np.clip(inverse @ error * 1.6 + velocity * compensation, -.19, .19)
        previous = self.data.ctrl[self.actuators]
        slew = 1.4 * self.dt
        goal = np.clip(self.data.qpos[self.qpos] + offset, previous - slew, previous + slew)
        self.data.ctrl[self.actuators] = np.clip(goal, self.lower, self.upper)

    def step(self, command):
        target = np.asarray(command.ee_position_world_m)
        base = self.data.xpos[self.model.body(self.arm.base_name).id]
        if not .81 <= target[2] <= 1.55 or np.linalg.norm(target - base) > .77:
            raise MotionLimitError(f"{self.arm.prefix} TCP outside workspace")
        self.target = target, rotation(command.ee_quaternion_wxyz)
        twist = np.r_[command.linear_velocity_world_m_s, command.angular_velocity_world_rad_s]
        self.scene.advance(self, twist)

    def hold_target(self):
        if self.target is not None:
            self._servo(*self.target, np.zeros(6))

    def stop_motion(self):
        pose = self.arm.get_site_pose(self.data)
        self.target = pose.pos.copy(), rotation(pose.quat)
        self.data.ctrl[self.actuators] = np.clip(self.data.qpos[self.qpos], self.lower, self.upper)

    def set_gripper(self, *, closed, remaining_sim_s=None):
        deadline = self.scene.sim_time_s() + remaining_sim_s if remaining_sim_s is not None else None
        self.data.ctrl[self.arm.gripper_id] = self.closed if closed else self.open
        # The closed action may settle on an object at an intermediate opening.
        for _ in range(40):
            if deadline is not None and self.scene.sim_time_s() + self.dt > deadline + 1e-9:
                raise MotionLimitError("Gripper would exceed the remaining simulation time")
            self.scene.advance()
        if not closed and min(self.read_state().gripper_opening) < .94:
            raise MotionLimitError(f"{self.arm.prefix} gripper failed to release to 94% opening")


class AutoBioDualAdapter:
    """Own the scene, clock, camera frames and motion protection for both arms."""

    dt = .01

    def __init__(self, task_name, arm_names=("arm1", "arm2")):
        previous = Path.cwd()
        if str(AUTOBIO) not in sys.path:
            sys.path.insert(0, str(AUTOBIO))
        try:
            os.chdir(AUTOBIO)
            from task import create_task
            self.task = create_task(task_name)
        finally:
            os.chdir(previous)
        self.model, self.data = self.task.model, self.task.data
        self.deadline = float(self.task.time_limit)
        self.substeps = round(self.dt / self.task.dt)
        if not np.isclose(self.substeps * self.task.dt, self.dt, rtol=0, atol=1e-10):
            raise ValueError("Aloha control period must span a whole number of simulator steps")
        self.arms = dict(zip(arm_names, (AlohaArmAdapter(self, self.task.arm1),
                                         AlohaArmAdapter(self, self.task.arm2)), strict=True))
        self.camera_views = tuple(self.model.camera(index).name for index in range(self.model.ncam))
        self.width, self.height = 1280, 960
        self.renderer = mujoco.Renderer(self.model, self.height, self.width)
        self.arm_geoms = {
            index: name
            for index in range(self.model.ngeom)
            for name, adapter in self.arms.items()
            if self.model.body(self.model.geom_bodyid[index]).name.startswith(adapter.arm.prefix)
        }

    def reset(self, layout_id, episode_directory):
        self.directory = Path(episode_directory).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.frame = 0
        self.task.reset(int(layout_id.rsplit("_", 1)[-1]))
        mujoco.mj_forward(self.model, self.data)
        for arm in self.arms.values():
            arm.stop_motion()

    def sim_time_s(self):
        return float(self.data.time)

    def task_deadline_s(self, layout_id):
        """Read the platform's original task duration for this layout."""
        return float(self.deadline)

    def advance(self, active=None, twist=None):
        if self.sim_time_s() + self.dt > self.deadline + 1e-9:
            raise MotionLimitError("Next control period exceeds the original simulation deadline")
        try:
            for arm in self.arms.values():
                if arm is active:
                    arm._servo(*arm.target, twist)
                else:
                    arm.hold_target()
            for _ in range(self.substeps):
                old_time = self.sim_time_s()
                self.task.step()
                if not np.isclose(self.sim_time_s() - old_time, self.task.dt, rtol=0, atol=1e-9):
                    raise InfrastructureError("Unexpected MuJoCo physics clock step")
                if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
                    raise MotionLimitError("Nonfinite MuJoCo state")
                for name, arm in self.arms.items():
                    if np.max(np.abs(self.data.qvel[arm.dofs])) > arm.joint_speed_limit_rad_s:
                        raise MotionLimitError(f"{name} joint velocity exceeds {arm.joint_speed_limit_rad_s} rad/s")
                for contact in self.data.contact:
                    name = self.arm_geoms.get(contact.geom1)
                    other = self.arm_geoms.get(contact.geom2)
                    if name and other and name != other and contact.dist < -.0005:
                        raise MotionLimitError(f"Inter-arm collision between {name} and {other}")
        except (MotionLimitError, InfrastructureError):
            for arm in self.arms.values():
                arm.stop_motion()
            raise

    def capture(self, views):
        frames = {}
        for view in views:
            self.renderer.update_scene(self.data, camera=view)
            projection = self.renderer.scene.camera[0]
            focal = self.height * projection.frustum_near / (projection.frustum_top - projection.frustum_bottom)
            rgb = self.renderer.render().copy()
            self.renderer.enable_depth_rendering()
            try:
                depth = self.renderer.render().copy()
            finally:
                self.renderer.disable_depth_rendering()
            stem = self.directory / f"{self.frame:04d}_{view.replace('/', '_').replace(':', '_')}"
            rgb_path, depth_path = stem.with_suffix(".png"), stem.with_suffix(".npy.gz")
            Image.fromarray(rgb).save(rgb_path)
            with gzip.open(depth_path, "wb", compresslevel=1) as stream:
                np.save(stream, depth, allow_pickle=False)
            cid = self.model.camera(view).id
            optical = self.data.cam_xmat[cid].reshape(3, 3) @ np.diag([1., -1., -1.])
            frames[view] = dict(
                rgb=str(rgb_path), depth_m=str(depth_path),
                K=[[focal, 0, (self.width - 1) / 2], [0, focal, (self.height - 1) / 2], [0, 0, 1]],
                position_world_m=self.data.cam_xpos[cid].tolist(),
                quat_world_from_optical_wxyz=quaternion(optical),
            )
        self.frame += 1
        return frames

    def close(self):
        self.renderer.close()
