"""LabUtopia scene, Franka drive, synchronized RGB-D and Shake evaluator."""
import json
from types import SimpleNamespace
from queue import Queue
from pathlib import Path

import carb
import cv2
import numpy as np
import omni.usd
from isaacsim.sensors.camera import Camera
from isaacsim.core.api import World
from isaacsim.core.utils.types import ArticulationAction
from pxr import UsdGeom
from scipy.spatial.transform import Rotation
from isaacsim.core.utils.stage import add_reference_to_stage
from omegaconf import OmegaConf

from factories.robot_factory import create_robot
from factories.task_factory import create_task
from robots.franka.rmpflow_controller import RMPFlowController
from utils.object_utils import ObjectUtils

from robot_base.adapter import ArmState, InfrastructureError, MotionLimitError
from robot_base.geometry import quaternion
from robot_base.io import sha256
from tasks.shake.protocol import LAYOUTS, PLAN


class ShakePlatform:
    def __init__(self, repo: Path):
        self.repo = repo
        settings = carb.settings.get_settings()
        settings.set("/physics/cooking/ujitsoCollisionCooking", False)
        settings.set("/physics/cooking/ujitsoRemoteCacheEnabled", False)
        self.config = OmegaConf.load(repo / "config/level1_shake.yaml")
        self.world = World(stage_units_in_meters=1.0, physics_prim_path="/physicsScene", backend="numpy")
        self.dt = self.world.get_physics_dt()
        self.robot = create_robot(self.config.robot.type, position=np.array(self.config.robot.position))
        self.stage = omni.usd.get_context().get_stage()
        print("Loading native Shake scene", flush=True)
        add_reference_to_stage(str(repo / self.config.usd_path), "/World")
        ObjectUtils.get_instance(self.stage)
        print("Initializing native Shake task", flush=True)
        self.task = create_task(self.config.task_type, cfg=self.config, world=self.world,
                                stage=self.stage, robot=self.robot)
        print("Native task initialized", flush=True)
        self.robot.initialize()
        self.drive = RMPFlowController("shake_rmp", self.robot, physics_dt=self.dt)
        self.cameras = {}
        for camera_cfg, camera in zip(self.config.cameras, self.task.cameras):
            if camera_cfg.name == "camera_1":
                camera.add_distance_to_image_plane_to_frame()
                self.cameras[camera_cfg.name] = camera
            else:
                camera.destroy()
        overhead = Camera("/World/ShakeInspectionCamera", frequency=60, resolution=(256, 256))
        overhead.set_world_pose(position=np.array([0.28, 0., 1.65]),
                                orientation=np.array([1., 0., 0., 0.]), camera_axes="usd")
        overhead.set_focal_length(5.0)
        overhead.set_clipping_range(0.05, 4.0)
        overhead.initialize()
        overhead.add_distance_to_image_plane_to_frame()
        self.cameras["overhead"] = overhead
        self.camera_views = tuple(self.cameras)
        self.evaluation_state = None
        self.directory = None
        self.frame_number = 0
        self.ticks = 0
        # The explicit native check overrides cfg.task.max_steps for this task.
        self.frame_limit = PLAN["budgets"]["native_max_steps"]
        from controllers.shake_controller import ShakeTaskController
        self.native_success = ShakeTaskController.is_success
        self.solver = self.drive.rmp_flow.get_kinematics_solver()
        self.ee_frame = self.drive.rmp_flow_config["end_effector_frame_name"]
        self.arm_indices = np.arange(7)
        if not self.stage.GetPrimAtPath(self.config.obj_path).IsValid():
            raise InfrastructureError("Native Shake target prim is missing")
        self.tool_prim = self.stage.GetPrimAtPath("/World/Franka/panda_hand/tool_center")
        self.speed_limits = np.array([2.175] * 4 + [2.61] * 3)
        self.source_center = ObjectUtils.get_instance().get_geometry_center

    def reset_scene(self, seed):
        np.random.seed(seed)
        self.task.frame_idx = 0
        self.task.reset_needed = False
        self.task.current_obj_path = self.task.place_objects_with_visibility_management(
            self.task.current_obj_idx, far_distance=10.0)
        self.fingers = np.asarray(self.robot.gripper.joint_dof_indicies, dtype=int)
        self.drive.reset()
        # Initialize to a reachable, unloaded Panda posture before starting the clock.
        home = np.array([0., -.55, 0., -2.15, 0., 1.64, .75])
        self.robot.set_joint_positions(home, joint_indices=self.arm_indices)
        self.robot.set_joint_velocities(np.zeros_like(home), joint_indices=self.arm_indices)
        self.stop_motion()
        for _ in range(12):
            self.world.step(render=True)

    def _ee_pose(self):
        measured = self.robot.get_joint_positions()[self.arm_indices]
        return self.drive.rmp_flow.get_end_effector_pose(measured)

    def tool_transform(self):
        if not self.tool_prim.IsValid():
            raise InfrastructureError("Franka tool_center prim is unavailable")
        matrix = UsdGeom.XformCache().GetLocalToWorldTransform(self.tool_prim)
        position, rotation = self._ee_pose()
        native_rotation = matrix.ExtractRotationQuat()
        vector = [*native_rotation.GetImaginary(), native_rotation.GetReal()]
        tool_rotation = Rotation.from_quat(vector).as_matrix()
        return {"position_m": (rotation.T @ (np.array(matrix.ExtractTranslation()) - position)).tolist(),
                "quaternion_wxyz": quaternion(rotation.T @ tool_rotation)}

    def prepare_calibration(self):
        self.reset_scene(LAYOUTS["dev_00"])
        self.evaluation_state = None

    def identity(self):
        return {"platform": "LabUtopia / Isaac Sim 5.1", "robot": "Franka Panda",
                "adapter_revision": sha256(Path(__file__).resolve()),
                "configuration": {"configuration_sha256": sha256(self.repo / "config/level1_shake.yaml"),
                                  "scene_sha256": sha256(self.repo / self.config.usd_path),
                                  "evaluation_sha256": sha256(self.repo / "controllers/shake_controller.py"),
                                  "task_sha256": sha256(self.repo / "tasks/shake_task.py"),
                                  "physics_dt_s": self.dt, "backend": "numpy",
                                  "renderer": PLAN["platform"]["render_configuration"]}}

    def task_deadline_s(self, layout_id):
        # ShakeTask.step passes an explicit max_steps=2000 to check_frame_limits.
        return self.frame_limit * self.dt

    def sim_time_s(self):
        return self.ticks * self.dt

    def read_state(self):
        position, orientation = self._ee_pose()
        speeds = self.robot.get_joint_velocities()[self.arm_indices]
        opening = self.robot.get_joint_positions()[self.fingers] / 0.04
        return ArmState(position, quaternion(orientation),
                        float(np.max(np.abs(speeds) / self.speed_limits)), opening)

    def step(self, command):
        position = np.asarray(command.ee_position_world_m)
        if not np.isfinite(position).all() or not np.all(
            (position >= [-0.65, -0.6, 0.76]) & (position <= [0.57, 0.6, 1.82])
        ):
            raise MotionLimitError(f"End effector target outside workspace: {position.tolist()}")
        current = self.robot.get_joint_positions()[self.arm_indices]
        joints, converged = self.solver.compute_inverse_kinematics(
            self.ee_frame, position, np.asarray(command.ee_quaternion_wxyz),
            warm_start=current, position_tolerance=0.001, orientation_tolerance=0.01,
        )
        if not converged:
            raise MotionLimitError(f"Lula IK could not reach {position.tolist()}")
        lower = self.robot.dof_properties["lower"][self.arm_indices]
        upper = self.robot.dof_properties["upper"][self.arm_indices]
        if not np.isfinite(joints).all() or np.any(joints < lower) or np.any(joints > upper):
            raise MotionLimitError(
                f"Lula IK exceeded articulation limits: q={joints.tolist()}, "
                f"lower={lower.tolist()}, upper={upper.tolist()}")
        permitted = self.speed_limits * self.dt
        joints = current + np.clip(joints - current, -permitted, permitted)
        self.robot.apply_action(ArticulationAction(joint_positions=joints, joint_indices=self.arm_indices))
        self._advance()

    def stop_motion(self):
        current = self.robot.get_joint_positions()[self.arm_indices]
        self.robot.apply_action(ArticulationAction(joint_positions=current, joint_indices=self.arm_indices))

    def set_gripper(self, *, closed, remaining_sim_s=None):
        n_steps = 36
        if ((self.evaluation_state is not None and self.ticks + n_steps > self.frame_limit)
                or (remaining_sim_s is not None and n_steps * self.dt > remaining_sim_s + 1e-9)):
            from robot_base.session import _SimulationDeadline
            raise _SimulationDeadline("Gripper action would exceed the original Shake deadline")
        self.stop_motion()
        for index in self.fingers:
            self.robot.get_articulation_controller().switch_dof_control_mode(int(index), "position")
        target = np.full(len(self.fingers), 0.0 if closed else 0.04)
        self.robot.apply_action(ArticulationAction(joint_positions=target, joint_indices=self.fingers))
        for _ in range(n_steps):
            self._advance()
        actual = self.robot.get_joint_positions()[self.fingers]
        if closed and np.all(actual > .009):
            # Maintain a small squeeze relative to the measured contact aperture.
            # In air the normal zero-aperture reference remains in effect.
            squeeze = np.maximum(0., actual - .012)
            self.robot.apply_action(ArticulationAction(joint_positions=squeeze, joint_indices=self.fingers))
        if not np.isfinite(actual).all() or (not closed and np.max(abs(actual - target)) > .003):
            raise MotionLimitError(f"Franka fingers did not reach the open reference: {actual.tolist()}")

    def _center(self):
        return np.asarray(self.source_center(object_path=self.config.obj_path))

    def _advance(self):
        before = self.world.current_time_step_index
        self.world.step(render=True)
        if self.world.current_time_step_index - before != 1:
            raise InfrastructureError("Isaac Sim did not advance exactly one physics step")
        self.ticks += 1
        if self.evaluation_state is not None:
            native = self.evaluation_state
            native.state = {"object_position": self._center()}
            self.passed = bool(self.native_success(native))
            self.max_height_m = max(self.max_height_m,
                                    float(native.state["object_position"][2] - native._initial_position[2]))

    def reset(self, layout_id, episode_directory):
        self.evaluation_state = None
        self.directory = Path(episode_directory)
        self.frame_number = 0
        self.reset_scene(LAYOUTS[layout_id])
        self.ticks = 0
        self.passed = False
        self.max_height_m = 0.0
        self.evaluation_state = SimpleNamespace(
            _initial_position=self._center(), _shake_positions=[], _shake_count=0,
            _hold_positions=Queue(maxsize=60), _hold_step=0, _shake_success=False,
        )

    def evaluate(self):
        state = self.evaluation_state
        reason = "native_shake_verified" if self.passed else (
            "beaker_not_lifted" if self.max_height_m < .05 else
            "insufficient_shake_travel" if state._shake_count < 5 else "stable_hold_missing")
        return {"passed": self.passed, "reason": reason,
                "shake_count": state._shake_count, "hold_frames": state._hold_step,
                "max_height_gain_m": self.max_height_m, "physics_steps": self.ticks}

    def capture(self, views):
        for _ in range(2):
            self.world.render()
        self.frame_number += 1
        result = {}
        for key in views:
            camera = self.cameras[key]
            rgb = camera.get_rgb()
            depth = camera.get_depth()
            if np.shape(depth) not in {(256, 256), (256, 256, 1)} or np.shape(rgb) != (256, 256, 3):
                raise InfrastructureError(
                    f"{key} RGB-D frame is unavailable: RGB {np.shape(rgb)}, depth {np.shape(depth)}")
            depth = np.asarray(depth).reshape(256, 256)
            position, orientation = camera.get_world_pose(camera_axes="ros")
            prefix = self.directory / f"observation_{self.frame_number:03d}_{key}"
            rgb_path = prefix.with_suffix(".png")
            depth_path = prefix.with_suffix(".npy")
            if not cv2.imwrite(str(rgb_path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
                raise InfrastructureError(f"Could not save {rgb_path}")
            np.save(depth_path, depth)
            result[key] = {"rgb": str(rgb_path), "depth_m": str(depth_path),
                           "K": camera.get_intrinsics_matrix().tolist(),
                           "position_world_m": position.tolist(),
                           "quat_world_from_optical_wxyz": orientation.tolist()}
        return result

    def inspect(self, output):
        print("Capturing inspection frames", flush=True)
        self.reset_scene(LAYOUTS["dev_00"])
        frames = {}
        for key, camera in self.cameras.items():
            rgb = camera.get_rgb()
            depth = camera.get_depth()
            if depth is None:
                raise RuntimeError(f"{key} did not deliver optical depth")
            cv2.imwrite(str(output / f"{key}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            np.save(output / f"{key}_depth.npy", depth)
            position, orientation = camera.get_world_pose(camera_axes="ros")
            frames[key] = {"position": position.tolist(), "orientation": orientation.tolist(),
                           "K": camera.get_intrinsics_matrix().tolist()}
        tool = self.tool_transform()
        retained = self.robot.get_joint_positions()
        pose = self.drive.rmp_flow.get_end_effector_pose(retained[:7])
        info = {"robot_joints": retained.tolist(), "dt": self.dt, "camera": frames,
                "end_effector_position": pose[0].tolist(), "end_effector_rotation": pose[1].tolist(),
                "frame": self.drive.rmp_flow_config["end_effector_frame_name"], "tool": tool}
        (output / "inspection.json").write_text(json.dumps(info, indent=2))
        print("SHAKE_INSPECT_OK", flush=True)
