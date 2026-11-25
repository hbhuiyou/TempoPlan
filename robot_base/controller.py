"""Continuous TCP motion over a fixed-step Cartesian simulator adapter."""
import math

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .adapter import ArmAdapter, ArmState, CartesianCommand, GripperAdapter
from .geometry import ee_from_tcp, quaternion, rotation, tcp_from_ee
from .motion import MotionContract, SettlingMonitor, SmoothGovernor
from .trajectory import transit_profile


class MotionError(RuntimeError):
    """A motion reached a protection limit or failed to reach the endpoint."""


class PathTrackingError(MotionError):
    """The moving TCP exceeded the trajectory's position error limit."""

    def __init__(self, error_m, limit_m):
        super().__init__(f"TCP path position error {error_m:.4f} m exceeds its limit")
        self.details = {"path_position_error_m": error_m, "path_position_limit_m": limit_m}


class EndpointMotionError(MotionError):
    """The trajectory finished but its measured endpoint missed the limit."""

    def __init__(self, details):
        super().__init__(f"TCP endpoint error {details['endpoint_error_m']:.4f} m, "
                         f"{details['orientation_error_rad']:.4f} rad")
        self.details = details


def _position(value):
    array = np.asarray(value, dtype=float)
    if array.shape != (3,) or not np.isfinite(array).all():
        raise ValueError("Expected three finite world coordinates")
    return array


class ContinuousController:
    def __init__(
        self,
        adapter: ArmAdapter,
        tool,
        *,
        gripper: GripperAdapter | None = None,
        contract=None,
        max_linear_speed_m_s=.25,
        max_angular_speed_rad_s=1.5,
    ):
        for value in (adapter.dt, max_linear_speed_m_s, max_angular_speed_rad_s):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Control period and speed limits must be positive and finite")
        self.adapter = adapter
        self.gripper = gripper
        self._before_step = None
        self.dt = adapter.dt
        self.tool = {
            "position_m": _position(tool["position_m"]).tolist(),
            "quaternion_wxyz": quaternion(rotation(tool["quaternion_wxyz"])),
        }
        self.contract = contract if contract is not None else MotionContract()
        self.max_linear_speed_m_s = max_linear_speed_m_s
        self.max_angular_speed_rad_s = max_angular_speed_rad_s

    def _tcp(self, state: ArmState):
        position, pose = tcp_from_ee(
            _position(state.ee_position_world_m), state.ee_quaternion_wxyz, self.tool
        )
        return np.asarray(position), rotation(pose)

    def read_tcp_pose(self):
        """Read the measured tool center point in the world frame."""
        return self.tcp_pose_from_state(self.adapter.read_state())

    def tcp_pose_from_state(self, state):
        """Return the TCP pose carried by one already-read adapter state."""
        position, orientation = self._tcp(state)
        return position.tolist(), quaternion(orientation)

    def capabilities(self):
        """Report the common commands supported by this controller."""
        actions = ["read_tcp_pose", "move_tcp_pose", "move_relative", "rotate_relative", "hold"]
        if self.gripper is not None:
            actions.extend(["open_gripper", "close_gripper"])
        return {
            "actions": actions,
            "control_period_s": self.dt,
            "max_linear_speed_m_s": self.max_linear_speed_m_s,
            "max_angular_speed_rad_s": self.max_angular_speed_rad_s,
            "joint_posture_constraints": bool(getattr(self.adapter, "supports_joint_posture", False)),
        }

    def move_relative(self, delta_world_m, *, speed_m_s=.1, motion_context="unknown"):
        """Translate the current TCP by a model-selected world delta without rotating it."""
        delta = _position(delta_world_m)
        position, orientation = self.read_tcp_pose()
        return self.move_tcp_pose(_position(position) + delta, orientation,
                                  speed_m_s=speed_m_s, motion_context=motion_context)

    def rotate_relative(self, rotation_vector_world_rad, *, angular_speed_rad_s=.5,
                        motion_context="unknown"):
        """Apply a world-axis rotation about the current TCP, keeping its position."""
        delta = _position(rotation_vector_world_rad)
        if np.linalg.norm(delta) >= math.pi:
            raise ValueError("Relative rotation must be under pi radians per command")
        position, orientation = self.read_tcp_pose()
        target = Rotation.from_rotvec(delta).as_matrix() @ rotation(orientation)
        return self.move_tcp_pose(position, quaternion(target),
                                  angular_speed_rad_s=angular_speed_rad_s,
                                  motion_context=motion_context)

    def hold(self, seconds):
        """Hold the measured TCP pose for the requested simulated duration."""
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("Hold duration must be positive and finite")
        ticks = math.ceil(seconds / self.dt)
        initial = self.adapter.read_state()
        target_position, target_rotation = self._tcp(initial)
        zero = (0., 0., 0.)
        command = CartesianCommand(_position(initial.ee_position_world_m).tolist(),
                                   quaternion(rotation(initial.ee_quaternion_wxyz)), zero, zero)
        max_error = max_angle_error = 0.
        try:
            for _ in range(ticks):
                self._step(command)
                state = self.adapter.read_state()
                _, _, error, angle_error = self._errors(state, target_position, target_rotation)
                if (error > self.contract.endpoint_position_limit_m or
                        angle_error > self.contract.endpoint_angle_limit_rad):
                    raise MotionError(f"TCP hold drift {error:.4f} m, {angle_error:.4f} rad")
                max_error = max(max_error, error)
                max_angle_error = max(max_angle_error, angle_error)
        finally:
            self.adapter.stop_motion()
        return {"hold_s": ticks * self.dt, "steps": ticks,
                "maximum_position_error_m": max_error, "maximum_orientation_error_rad": max_angle_error}

    def _set_gripper(self, *, closed, remaining_sim_s=None):
        if self.gripper is None:
            raise NotImplementedError("This adapter has no configured gripper")
        self.gripper.set_gripper(closed=closed, remaining_sim_s=remaining_sim_s)
        return {"normalized_opening_per_joint": list(self.adapter.read_state().gripper_opening)}

    def open_gripper(self, *, remaining_sim_s=None):
        """Open the gripper and report its measured opening."""
        return self._set_gripper(closed=False, remaining_sim_s=remaining_sim_s)

    def close_gripper(self, *, remaining_sim_s=None):
        """Close the gripper and report its measured opening."""
        return self._set_gripper(closed=True, remaining_sim_s=remaining_sim_s)

    def _errors(self, state, position, orientation):
        actual_position, actual_orientation = self._tcp(state)
        distance = float(np.linalg.norm(actual_position - position))
        angle = float(Rotation.from_matrix(actual_orientation @ orientation.T).magnitude())
        return actual_position, actual_orientation, distance, angle

    def _step(self, command):
        if self._before_step is not None:
            self._before_step()
        self.adapter.step(command)

    def move_tcp_pose(
        self,
        position_world_m,
        quaternion_wxyz,
        *,
        speed_m_s=.1,
        angular_speed_rad_s=.5,
        motion_context="unknown",
        joint_bounds_rad=None,
    ):
        """Move toward a world TCP pose and return measured timing and errors."""
        if not 0 < speed_m_s <= self.max_linear_speed_m_s:
            raise ValueError("Linear speed exceeds the configured range")
        if not 0 < angular_speed_rad_s <= self.max_angular_speed_rad_s:
            raise ValueError("Angular speed exceeds the configured range")

        monitor = SettlingMonitor(self.dt, motion_context, self.contract)
        governor = SmoothGovernor(self.dt, self.contract)
        initial = self.adapter.read_state()
        opening = np.asarray(initial.gripper_opening, dtype=float)
        if motion_context == "empty" and not np.all(np.abs(opening - 1) <= .06):
            raise ValueError("Empty motion requires a measured open gripper")
        start, initial_rotation = self._tcp(initial)
        goal = _position(position_world_m)
        goal_rotation = rotation(quaternion_wxyz)
        bounds = ()
        if joint_bounds_rad:
            if not self.capabilities()["joint_posture_constraints"]:
                raise NotImplementedError("This adapter does not support joint posture constraints")
            bounds = tuple((name, float(lower), float(upper))
                           for name, (lower, upper) in sorted(joint_bounds_rad.items()))
            for name, lower, upper in bounds:
                if not name or not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
                    raise ValueError("Expected named finite joint bounds in radians")
        distance = float(np.linalg.norm(goal - start))
        angle = float(Rotation.from_matrix(goal_rotation @ initial_rotation.T).magnitude())
        profile = transit_profile(max(distance, angle * speed_m_s / angular_speed_rad_s),
                                  speed_m_s, self.dt)
        fractions = np.r_[0., [entry[0] for entry in profile]]
        ticks = np.arange(len(fractions))
        slerp = Slerp([0., 1.], Rotation.from_matrix([initial_rotation, goal_rotation]))
        prev_position = _position(initial.ee_position_world_m)
        prev_rotation = rotation(initial.ee_quaternion_wxyz)
        phase = 0.
        samples = []
        settling = []
        state = initial

        try:
            for _ in range(math.ceil(len(profile) / self.contract.minimum_rate) + 2):
                phase = min(float(len(profile)), phase + governor.rate)
                fraction = float(np.interp(phase, ticks, fractions))
                target_position = start + (goal - start) * fraction
                target_rotation = slerp(fraction).as_matrix()
                ee_position, ee_quaternion = ee_from_tcp(
                    target_position, quaternion(target_rotation), self.tool
                )
                ee_rotation = rotation(ee_quaternion)
                linear = (np.asarray(ee_position) - prev_position) / self.dt
                angular = Rotation.from_matrix(ee_rotation @ prev_rotation.T).as_rotvec() / self.dt
                self._step(CartesianCommand(ee_position, ee_quaternion, linear, angular, bounds))
                state = self.adapter.read_state()
                _, _, error, angle_error = self._errors(state, target_position, target_rotation)
                samples.append({"fraction": fraction, "rate_scale": governor.rate,
                                "position_error_m": error, "orientation_error_rad": angle_error})
                if error > self.contract.path_position_limit_m:
                    raise PathTrackingError(error, self.contract.path_position_limit_m)
                prev_position, prev_rotation = np.asarray(ee_position), ee_rotation
                governor.update(error, angle_error)
                if phase == len(profile):
                    break
            else:
                raise MotionError("TCP trajectory did not finish within the step budget")

            ee_position, ee_quaternion = ee_from_tcp(goal, quaternion(goal_rotation), self.tool)
            zero = (0., 0., 0.)
            hold = CartesianCommand(ee_position, ee_quaternion, zero, zero, bounds)
            max_settle_steps = math.ceil(self.contract.settle_timeout_s / self.dt)
            for tick in range(max_settle_steps + 1):
                actual_position, actual_rotation, error, angle_error = self._errors(state, goal, goal_rotation)
                reason = monitor.update(actual_position, quaternion(actual_rotation), error, angle_error,
                                        state.max_joint_speed_fraction, state.gripper_opening)
                settling.append({"step": tick, "position_error_m": error,
                                 "orientation_error_rad": angle_error,
                                 "joint_speed_fraction": state.max_joint_speed_fraction,
                                 "gripper_opening": list(state.gripper_opening)})
                if reason or tick == max_settle_steps:
                    break
                self._step(hold)
                state = self.adapter.read_state()
        finally:
            self.adapter.stop_motion()

        result = {
            "endpoint_error_m": error,
            "orientation_error_rad": angle_error,
            "trajectory_s": len(samples) * self.dt,
            "settling_s": tick * self.dt,
            "settled": reason is not None,
            "settling_stop_reason": reason or "settle_budget_exhausted",
            "samples": samples,
            "settling": settling,
        }
        if error > self.contract.endpoint_position_limit_m or angle_error > self.contract.endpoint_angle_limit_rad:
            raise EndpointMotionError({**result, "endpoint_stable": monitor.is_stable()})
        return result
