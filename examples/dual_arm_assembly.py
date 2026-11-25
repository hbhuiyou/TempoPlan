"""Policy template for a stabilizing arm and an assembling arm."""
from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.geometry import quaternion, rotation
from robot_base.session import Action


@dataclass(frozen=True)
class ArmPlan:
    arm: str
    actions: Sequence[Action]
    retry_endpoint: bool = False


class DualArmAssemblyPolicy:
    """Turn live, reviewed observations into explicit plans for one arm at a time."""

    def __init__(self, decide, views):
        self.decide = decide
        self.views = tuple(views)

    def __call__(self, session):
        capabilities = session.capabilities()
        feedback = []
        while True:
            observation = session.observe(self.views)
            plan = self.decide(capabilities, observation, feedback)
            if plan is None:
                return
            feedback = session.execute_plan(
                plan.actions, arm=plan.arm, measurement_id=observation["measurement_id"],
                retry_endpoint=plan.retry_endpoint,
            )
            if session.action_failed:
                return


def axial_step(
    observation, *, arm, axis_world, turn_rad, advance_m, speed_m_s, angular_speed_rad_s,
):
    """Build a small signed translation and rotation about the measured TCP."""
    axis = np.asarray(axis_world, dtype=float)
    if axis.shape != (3,) or not np.isfinite(axis).all() or not np.any(axis):
        raise ValueError("Specify a finite nonzero world axis from the current observation")
    if not math.isfinite(advance_m) or not math.isfinite(turn_rad) or abs(turn_rad) >= math.pi:
        raise ValueError("Use a finite advance and a signed turn smaller than pi radians")
    axis = axis / np.max(np.abs(axis))
    axis = axis / np.linalg.norm(axis)
    pose = observation["arms"][arm]
    position = np.asarray(pose["position_world_m"]) + axis * advance_m
    attitude = Rotation.from_rotvec(axis * turn_rad).as_matrix() @ rotation(pose["quaternion_wxyz"])
    return Action("move_tcp_pose", {
        "position_world_m": position.tolist(),
        "quaternion_wxyz": quaternion(attitude),
        "speed_m_s": speed_m_s,
        "angular_speed_rad_s": angular_speed_rad_s,
        "motion_context": "visually_held",
    })
