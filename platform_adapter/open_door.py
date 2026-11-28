"""Native LabUtopia Open Door scene, Panda drive and evaluator."""
from pathlib import Path

import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.sensors.camera import Camera
from omegaconf import OmegaConf

from controllers.open_controller import OpenTaskController
from factories.robot_factory import create_robot
from factories.task_factory import create_task
from robots.franka.rmpflow_controller import RMPFlowController
from utils.object_utils import ObjectUtils

from platform_adapter.shake import ShakePlatform
from robot_base.adapter import ArmState, InfrastructureError, MotionLimitError
from robot_base.geometry import quaternion
from robot_base.io import sha256
from robot_base.session import _SimulationDeadline
from tasks.open_door.protocol import DEVELOPMENT, LAYOUTS, VIEWS


CONFIG = "config/level3_open.yaml"


class OpenDoorPlatform(ShakePlatform):
    """Use the existing LabUtopia Panda TCP and synchronized RGB-D interfaces."""

    def __init__(self, repo):
        self.repo = repo
        self.config = OmegaConf.load(repo / CONFIG)
        self.world = World(stage_units_in_meters=1., physics_prim_path="/physicsScene", backend="numpy")
        self.dt = self.world.get_physics_dt()
        self.frame_limit = int(self.config.task.max_steps)
        self.robot = create_robot(self.config.robot.type, position=np.asarray(self.config.robot.position))
        self.stage = omni.usd.get_context().get_stage()
        add_reference_to_stage(str(repo / self.config.usd_path), "/World")
        self.objects = ObjectUtils.get_instance(self.stage)
        task_config = self.config.copy()
        task_config.cameras = []
        self.task = create_task(self.config.task_type, cfg=task_config, world=self.world,
                                stage=self.stage, robot=self.robot)
        self.robot.initialize()
        self.drive = RMPFlowController("open_door_rmp", self.robot, physics_dt=self.dt)
        self.solver = self.drive.rmp_flow.get_kinematics_solver()
        self.ee_frame = self.drive.rmp_flow_config["end_effector_frame_name"]
        self.arm_indices = np.arange(7)
        self.speed_limits = np.array([2.175] * 4 + [2.61] * 3)
        self.tool_prim = self.stage.GetPrimAtPath("/World/Franka/panda_hand/tool_center")
        controller = self.robot.get_articulation_controller()
        stiffness, damping = (np.array(gain, copy=True) for gain in controller.get_gains())
        stiffness[self.arm_indices] *= 2.
        damping[self.arm_indices] *= np.sqrt(2.)
        controller.set_gains(kps=stiffness, kds=damping, save_to_usd=False)
        self.arm_gains = [stiffness[self.arm_indices].tolist(), damping[self.arm_indices].tolist()]
        self.cameras = {
            VIEWS[0]: self._camera(VIEWS[0], [-.25, -.78, 1.52], [.54, .045, 1.17]),
            VIEWS[1]: self._camera(VIEWS[1], [-.22, .72, 1.49], [.54, .05, 1.18]),
        }
        self.camera_views = VIEWS
        # BaseController owns the native hold requirement. Its initializer
        # would also construct a collector and policy, which scoring doesn't need.
        self.native = object.__new__(OpenTaskController)
        self.native.REQUIRED_SUCCESS_STEPS = 60
        self.evaluation_state = None
        self.ticks = 0

    @staticmethod
    def _camera(name, position, look_at):
        position = np.asarray(position)
        forward = np.asarray(look_at) - position
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0., 0., 1.])
        right /= np.linalg.norm(right)
        down = np.cross(forward, right)
        camera = Camera(f"/World/OpenDoor_{name}", frequency=60, resolution=(256, 256))
        camera.set_world_pose(position=position,
                              orientation=quaternion(np.column_stack((right, down, forward))),
                              camera_axes="ros")
        camera.set_focal_length(2.25)
        camera.set_clipping_range(.05, 4.)
        camera.initialize()
        camera.add_distance_to_image_plane_to_frame()
        return camera

    def reset_scene(self, layout_id):
        obj, seed, material = LAYOUTS[layout_id]
        np.random.seed(seed)
        self.task.current_obj_idx = obj
        self.task.current_material_idx = material
        self.task.reset()
        self.fingers = np.asarray(self.robot.gripper.joint_dof_indicies, dtype=int)
        self.drive.reset()
        home = np.array([0., -.55, 0., -2.15, 0., 1.64, .75])
        self.robot.set_joint_positions(home, joint_indices=self.arm_indices)
        self.robot.set_joint_velocities(np.zeros_like(home), joint_indices=self.arm_indices)
        self.gripper_closed = False
        self.stop_motion()
        self.robot.apply_action(ArticulationAction(joint_positions=np.full(len(self.fingers), .04),
                                                   joint_indices=self.fingers))
        for _ in range(12):
            self.world.step(render=True)
        self.ticks = 0
        self.previous_joint_positions = self.robot.get_joint_positions()[self.arm_indices].copy()
        self.measured_joint_speed_fraction = 0.
        self.speed_trace = []

    def prepare_calibration(self):
        self.evaluation_state = None
        self.reset_scene(DEVELOPMENT[0])

    def identity(self):
        paths = (CONFIG, self.config.usd_path, "controllers/open_controller.py",
                 "controllers/base_controller.py", "tasks/open_close_task.py",
                 "tasks/single_object_task.py", "tasks/base_task.py", "utils/object_utils.py")
        return {
            "platform": "LabUtopia / Isaac Sim 5.1", "robot": "Franka Panda",
            "adapter_revision": sha256(Path(__file__)),
            "configuration": {
                "native_files": {path: sha256(self.repo / path) for path in paths},
                "physics_dt_s": self.dt, "frame_limit": self.frame_limit,
                "rgbd_views": self.camera_views, "skip_material_loading": True,
                "arm_drive_gains": self.arm_gains,
                "native_hold_steps": self.native.REQUIRED_SUCCESS_STEPS,
                "joint_speed_measurement": "encoder_difference_per_physics_step",
            },
        }

    def reset(self, layout_id, episode_directory):
        self.evaluation_state = None
        self.directory = Path(episode_directory)
        self.frame_number = 0
        self.reset_scene(layout_id)
        self.evaluation_state = self.task.current_sub_obj_path
        self.native.initial_handle_position = self._handle()
        if self.native.initial_handle_position is None:
            raise InfrastructureError("The native door handle prim is missing")
        self.native._last_failure_reason = None
        self.native.check_success_counter = 0
        self.max_handle_travel = 0.

    def read_state(self):
        position, orientation = self._ee_pose()
        opening = self.robot.get_joint_positions()[self.fingers] / .04
        return ArmState(position, quaternion(orientation), self.measured_joint_speed_fraction, opening)

    def step(self, command):
        position = np.asarray(command.ee_position_world_m)
        if not np.isfinite(position).all() or not np.all(
            (position >= [-.65, -.60, .76]) & (position <= [.57, .60, 1.82])
        ):
            raise MotionLimitError(f"End effector target outside workspace: {position.tolist()}")
        current = self.robot.get_joint_positions()[self.arm_indices]
        previous = current if self.joint_reference is None or self.gripper_closed else self.joint_reference
        orientation = np.asarray(command.ee_quaternion_wxyz)
        pose = np.r_[position, orientation]
        if self.joint_reference is not None and np.array_equal(pose, self.pose_reference):
            target = self.joint_reference
        else:
            target, converged = self.solver.compute_inverse_kinematics(
                self.ee_frame, position, orientation, warm_start=previous,
                position_tolerance=.001 if self.gripper_closed else .00025,
                orientation_tolerance=.01 if self.gripper_closed else .003,
            )
            if not converged:
                raise MotionLimitError(f"Lula IK could not reach {position.tolist()}")
        limits = self.robot.dof_properties
        if (not np.isfinite(target).all() or np.any(target < limits["lower"][self.arm_indices])
                or np.any(target > limits["upper"][self.arm_indices])):
            raise MotionLimitError(f"Lula IK exceeded the Panda articulation limits: {target.tolist()}")
        # Track the derivative of the IK reference with the simulated drives.
        # Held contact uses position tracking. Clear feedforward at each action boundary.
        moving = np.any(command.linear_velocity_world_m_s) or np.any(command.angular_velocity_world_rad_s)
        velocity = (target - previous) / self.dt if moving and not self.gripper_closed else np.zeros_like(current)
        velocity = np.clip(velocity, -self.speed_limits, self.speed_limits)
        step_limit = self.speed_limits * self.dt
        position_target = current + np.clip(target - current, -step_limit, step_limit)
        self.robot.apply_action(ArticulationAction(
            joint_positions=position_target, joint_velocities=velocity, joint_indices=self.arm_indices,
        ))
        self.joint_reference = target
        self.pose_reference = pose
        self._advance()

    def stop_motion(self):
        self.joint_reference = None
        self.pose_reference = None
        current = self.robot.get_joint_positions()[self.arm_indices]
        self.robot.apply_action(ArticulationAction(
            joint_positions=current, joint_velocities=np.zeros_like(current), joint_indices=self.arm_indices,
        ))

    def set_gripper(self, *, closed, remaining_sim_s=None):
        steps = 54
        if remaining_sim_s is not None and steps * self.dt > remaining_sim_s + 1e-9:
            raise _SimulationDeadline("Gripper action would exceed the original Open Door deadline")
        self.stop_motion()
        self.gripper_closed = closed
        target = np.full(len(self.fingers), 0. if closed else .04)
        self.robot.apply_action(ArticulationAction(joint_positions=target, joint_indices=self.fingers))
        for tick in range(steps):
            self._advance()
            if closed and tick == 35:
                aperture = self.robot.get_joint_positions()[self.fingers]
                if np.all(aperture > .010):
                    # Maintain a small squeeze once both fingers meet the rod.
                    target = np.maximum(0., aperture - .003)
                    self.robot.apply_action(ArticulationAction(joint_positions=target, joint_indices=self.fingers))
        actual = self.robot.get_joint_positions()[self.fingers]
        if not np.isfinite(actual).all() or (not closed and np.max(abs(actual - target)) > .003):
            raise MotionLimitError(f"Franka fingers did not reach the open reference: {actual.tolist()}")

    def _handle(self):
        return self.objects.get_geometry_center(object_path=self.evaluation_state)

    def _advance(self):
        before = self.world.current_time_step_index
        self.world.step(render=True)
        if self.world.current_time_step_index - before != 1:
            raise InfrastructureError("Isaac Sim did not advance exactly one physics step")
        self.ticks += 1
        positions = self.robot.get_joint_positions()[self.arm_indices]
        # Use displacement of each measured joint over the control period.
        # PhysX velocities can include contact impulses even at a stationary pose.
        rates = (positions - self.previous_joint_positions) / self.dt
        self.previous_joint_positions = positions.copy()
        self.measured_joint_speed_fraction = float(np.max(abs(rates) / self.speed_limits))
        if self.evaluation_state is not None:
            raw_rates = self.robot.get_joint_velocities()[self.arm_indices]
            self.speed_trace.append([self.ticks, self.measured_joint_speed_fraction,
                                     float(np.max(abs(raw_rates) / self.speed_limits))])
            self._score_frame()

    def _score_frame(self):
        state = self._evaluation_frame()
        travel = np.linalg.norm(state["object_position"] - self.native.initial_handle_position)
        self.max_handle_travel = max(self.max_handle_travel, float(travel))
        if self.native._check_success(state):
            self.native.check_success_counter += 1
        else:
            self.native.check_success_counter = 0

    def _evaluation_frame(self):
        return {"object_position": self._handle(), "gripper_position": self.robot.get_gripper_position()}

    def evaluate(self):
        np.savetxt(self.directory / "joint_speed_trace.csv", np.asarray(self.speed_trace).reshape(-1, 3),
                   delimiter=",", header="step,encoder_speed_fraction,physx_speed_fraction", comments="")
        state = self._evaluation_frame()
        hold = self.native.check_success_counter
        passed = hold >= self.native.REQUIRED_SUCCESS_STEPS
        passing_now = self.native._check_success(state)
        return {
            "passed": passed,
            "reason": "native_open_verified" if passed else (
                "native_hold_incomplete" if passing_now else self.native._last_failure_reason),
            "native_object": self.task.current_obj_path.rsplit("/", 1)[-1],
            "handle_displacement_m": float(np.linalg.norm(state["object_position"] -
                                                          self.native.initial_handle_position)),
            "gripper_clearance_m": float(np.linalg.norm(state["gripper_position"] - state["object_position"])),
            "max_handle_displacement_m": self.max_handle_travel,
            "consecutive_success_steps": hold, "physics_steps": self.ticks,
        }

