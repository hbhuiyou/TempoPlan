"""LabUtopia Level-2 scene and native PickPour evaluator."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import omni.physx
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.sensors.camera import Camera
from omegaconf import OmegaConf
from scipy.spatial.transform import Rotation

from controllers.pickpour_controller import Phase, PickPourTaskController
from factories.robot_factory import create_robot
from factories.task_factory import create_task
from robots.franka.rmpflow_controller import RMPFlowController
from utils.object_utils import ObjectUtils
from utils.task_utils import TaskUtils

from robot_base.adapter import InfrastructureError, MotionLimitError
from robot_base.geometry import quaternion
from robot_base.io import sha256, write_json
from platform_adapter.shake import ShakePlatform

CONFIG = "config/level2_PourLiquid.yaml"
LAYOUTS = {"dev_00": 121, "reserved_00": 42}
VIEWS = ("overhead", "camera_1")


class PourPlatform(ShakePlatform):
    """Reuse the Panda drive, tool calibration and RGB-D capture from Shake."""

    def __init__(self, repo):
        self.repo = repo
        self.config = OmegaConf.load(repo / CONFIG)
        self.world = World(stage_units_in_meters=1.0, physics_prim_path="/physicsScene", backend="numpy")
        self.dt = self.world.get_physics_dt()
        self.robot = create_robot(self.config.robot.type, position=np.array(self.config.robot.position))
        self.stage = omni.usd.get_context().get_stage()
        add_reference_to_stage(str(repo / self.config.usd_path), "/World")
        self.objects = ObjectUtils.get_instance(self.stage)
        self.particles = [
            str(prim.GetPath()) for prim in self.stage.Traverse()
            if "Particle" in prim.GetTypeName() or any("Particle" in api for api in prim.GetAppliedSchemas())
        ]
        if self.particles:
            omni.physx.get_physx_interface().overwrite_gpu_setting(1)
        self.task = create_task(self.config.task_type, cfg=self.config, world=self.world,
                                stage=self.stage, robot=self.robot)
        self.robot.initialize()
        self.drive = RMPFlowController("pour_rmp", self.robot, physics_dt=self.dt)
        oblique, *unused = self.task.cameras
        oblique.add_distance_to_image_plane_to_frame()
        for camera in unused:
            camera.destroy()
        overhead = Camera("/World/PourInspectionCamera", frequency=60, resolution=(256, 256))
        overhead.set_world_pose(position=np.array([.28, -.065, 2.15]),
                                orientation=np.array([1., 0., 0., 0.]), camera_axes="usd")
        overhead.set_focal_length(5.)
        overhead.set_clipping_range(.05, 4.)
        overhead.initialize()
        overhead.add_distance_to_image_plane_to_frame()
        self.cameras = {"overhead": overhead, "camera_1": oblique}
        self.camera_views = VIEWS
        self.evaluation_state = None
        self.ticks = 0
        self.frame_limit = int(self.config.task.max_steps)
        self.solver = self.drive.rmp_flow.get_kinematics_solver()
        self.ee_frame = self.drive.rmp_flow_config["end_effector_frame_name"]
        self.arm_indices = np.arange(7)
        self.tool_prim = self.stage.GetPrimAtPath("/World/Franka/panda_hand/tool_center")
        self.speed_limits = np.array([2.175] * 4 + [2.61] * 3)
        drive = self.robot.get_articulation_controller()
        stiffness, damping = (np.array(gains, copy=True) for gains in drive.get_gains())
        # The Cartesian driver tracks a position at every tick. Tune the arm
        # position drive for this mode, preserving effort limits and finger gains.
        stiffness[self.arm_indices] *= 2.
        damping[self.arm_indices] *= np.sqrt(2.)
        drive.set_gains(kps=stiffness, kds=damping, save_to_usd=False)
        self.arm_gains = {"stiffness": stiffness[self.arm_indices].tolist(),
                          "damping": damping[self.arm_indices].tolist()}

    def reset_scene(self, seed):
        np.random.seed(seed)
        self.task.frame_idx = 0
        self.task.reset_needed = False
        self.task.current_obj_path = self.task.place_objects_with_visibility_management(self.task.current_obj_idx)
        self.task.randomize_object_position(self.task.target_path, self.config.task.left_pos)
        self.fingers = np.asarray(self.robot.gripper.joint_dof_indicies, dtype=int)
        self.drive.reset()
        home = np.array([0., -.55, 0., -2.15, 0., 1.64, .75])
        # A fixed clear pose above the source side of the workspace, shared by all layouts.
        _, orientation = self.solver.compute_forward_kinematics(self.ee_frame, home)
        orientation = Rotation.from_euler("xyz", [0, -90, 20], degrees=True).as_matrix() @ orientation
        home, converged = self.solver.compute_inverse_kinematics(
            self.ee_frame, np.array([.14, .08, .95]), np.asarray(quaternion(orientation)),
            warm_start=home, position_tolerance=.001, orientation_tolerance=.01,
        )
        lower = self.robot.dof_properties["lower"][self.arm_indices]
        upper = self.robot.dof_properties["upper"][self.arm_indices]
        if not converged or not np.isfinite(home).all() or np.any(home < lower) or np.any(home > upper):
            raise InfrastructureError("Cannot initialize the fixed Pour Liquid clearance pose")
        self.robot.set_joint_positions(home, joint_indices=self.arm_indices)
        self.robot.set_joint_velocities(np.zeros_like(home), joint_indices=self.arm_indices)
        self.stop_motion()
        for _ in range(12):
            self.world.step(render=True)

    def prepare_calibration(self):
        self.reset_scene(LAYOUTS["dev_00"])

    def identity(self):
        paths = {
            "configuration": CONFIG, "scene": self.config.usd_path,
            "evaluation": "controllers/pickpour_controller.py", "task": "tasks/pickpour_task.py",
            "base_task": "tasks/base_task.py", "task_utils": "utils/task_utils.py",
            "object_utils": "utils/object_utils.py",
        }
        return {
            "platform": "LabUtopia / Isaac Sim 5.1", "robot": "Franka Panda",
            "adapter_revision": sha256(Path(__file__)),
            "configuration": {
                **{f"{key}_sha256": sha256(self.repo / path) for key, path in paths.items()},
                "physics_dt_s": self.dt, "particle_prims": self.particles,
                "gpu_dynamics_override": bool(self.particles), "skip_material_loading": True,
                "arm_drive_gains": self.arm_gains,
            },
        }

    def reset(self, layout_id, episode_directory):
        self.evaluation_state = None
        self.directory = Path(episode_directory)
        self.frame_number = 0
        self.reset_scene(LAYOUTS[layout_id])
        self.ticks = 0
        self.passed = False
        self.max_height_m = 0.
        self.source = self.task.current_obj_path
        self.target = self.task.target_path
        self.target_center = self.objects.get_geometry_center(object_path=self.target)
        self.evaluation_state = SimpleNamespace(
            initial_position=None, initial_quaternion=None, current_phase=Phase.PICKING,
            pour_complete=False, return_complete=False, return_timer=0., last_error_info=None,
            task_utils=TaskUtils.get_instance(),
        )
        self.track = []
        self._score_frame()

    def set_gripper(self, *, closed, remaining_sim_s=None):
        super().set_gripper(closed=closed, remaining_sim_s=remaining_sim_s)
        if closed:
            aperture = self.robot.get_joint_positions()[self.fingers]
            if np.all(aperture > .009):
                # Side grasp contact needs less preload than the top grasp.
                self.robot.apply_action(ArticulationAction(
                    joint_positions=np.maximum(0., aperture - .004), joint_indices=self.fingers,
                ))

    def stop_motion(self):
        current = self.robot.get_joint_positions()[self.arm_indices]
        self.previous_ik = None
        self.previous_pose = None
        self.robot.apply_action(ArticulationAction(
            joint_positions=current, joint_velocities=np.zeros_like(current), joint_indices=self.arm_indices,
        ))

    def step(self, command):
        position = np.asarray(command.ee_position_world_m)
        if not np.isfinite(position).all() or np.any(position < [-.65, -.6, .76]) or np.any(
            position > [.57, .6, 1.82]
        ):
            raise MotionLimitError(f"End effector target outside workspace: {position.tolist()}")
        current = self.robot.get_joint_positions()[self.arm_indices]
        orientation = np.asarray(command.ee_quaternion_wxyz)
        pose = np.r_[position, orientation]
        if self.previous_pose is not None and np.allclose(pose, self.previous_pose, rtol=0, atol=1e-8):
            desired, converged = self.previous_ik, True
        else:
            # Track one IK branch across consecutive waypoints. In particular,
            # keep a fixed joint target while waiting for a Cartesian pose to settle.
            desired, converged = self.solver.compute_inverse_kinematics(
                self.ee_frame, position, orientation,
                warm_start=current if self.previous_ik is None else self.previous_ik,
                position_tolerance=.001, orientation_tolerance=.01,
            )
        lower = self.robot.dof_properties["lower"][self.arm_indices]
        upper = self.robot.dof_properties["upper"][self.arm_indices]
        if not converged or not np.isfinite(desired).all() or np.any(desired < lower) or np.any(desired > upper):
            raise MotionLimitError(f"No legal Panda IK solution for {position.tolist()}")
        permitted = self.speed_limits * self.dt
        target = current + np.clip(desired - current, -permitted, permitted)
        velocity = np.zeros_like(current)
        moving = np.any(command.linear_velocity_world_m_s) or np.any(command.angular_velocity_world_rad_s)
        if moving and self.previous_ik is not None:
            velocity = np.clip((desired - self.previous_ik) / self.dt, -self.speed_limits, self.speed_limits)
        self.previous_ik = desired.copy()
        self.previous_pose = pose
        self.robot.apply_action(ArticulationAction(
            joint_positions=target, joint_velocities=velocity, joint_indices=self.arm_indices,
        ))
        self._advance()

    def _advance(self):
        before = self.world.current_time_step_index
        self.world.step(render=True)
        if self.world.current_time_step_index - before != 1:
            raise InfrastructureError("Isaac Sim did not advance exactly one physics step")
        self.ticks += 1
        if self.evaluation_state is not None:
            self._score_frame()

    def _score_frame(self):
        state = self.evaluation_state
        center = self.objects.get_geometry_center(object_path=self.source)
        orientation = self.objects.get_transform_quat(object_path=f"{self.source}/mesh")
        if state.initial_position is None:
            state.initial_position = center.copy()
        self.max_height_m = max(self.max_height_m, float(center[2] - state.initial_position[2]))
        state.state = {
            "object_position": center, "object_size": self.objects.get_object_size(object_path=self.source),
            "object_name": self.source.rsplit("/", 1)[-1],
            "object_quaternion": orientation,
            "target_position": self.objects.get_geometry_center(object_path=self.target),
        }
        if state.current_phase != Phase.FINISHED and PickPourTaskController._check_phase_success(state):
            if state.current_phase == Phase.PICKING:
                state.current_phase = Phase.POURING
            else:
                state.current_phase = Phase.FINISHED
                self.passed = True
        self.track.append({
            "step": self.ticks, "source_center_m": center.tolist(), "source_quaternion": orientation.tolist(),
            "phase": state.current_phase.value, "pour_complete": bool(state.pour_complete),
            "return_complete": bool(state.return_complete), "return_timer": state.return_timer,
        })

    def evaluate(self):
        state = self.evaluation_state
        evidence = self.directory / "native_evaluation.json"
        write_json(evidence, {"target_center_m": self.target_center, "frames": self.track})
        return {
            "passed": self.passed, "reason": "native_pick_pour_verified" if self.passed else "native_pick_pour_incomplete",
            "last_error_info": state.last_error_info,
            "phase": state.current_phase.value, "max_height_gain_m": self.max_height_m,
            "pour_complete": bool(state.pour_complete), "return_complete": bool(state.return_complete),
            "return_timer": state.return_timer, "physics_steps": self.ticks,
            "particle_prims": self.particles, "native_evidence": evidence.name,
            "native_evidence_sha256": sha256(evidence),
        }
