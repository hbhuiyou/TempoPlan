"""Compose explicit action sequences with no platform-specific waypoints."""
import math

import numpy as np

from .session import Action


def offset_point(position_world_m, direction_world, distance_m):
    """Calculate a waypoint using the model's direction and distance."""
    point, direction = (np.asarray(value, dtype=float) for value in (position_world_m, direction_world))
    if any(value.shape != (3,) or not np.isfinite(value).all() for value in (point, direction)):
        raise ValueError("Expected finite XYZ coordinates and direction")
    if not np.any(direction) or not math.isfinite(distance_m) or distance_m < 0:
        raise ValueError("Expected a nonzero direction and finite nonnegative distance")
    direction = direction / np.max(np.abs(direction))
    return (point + direction * (distance_m / np.linalg.norm(direction))).tolist()


def grasp_actions(*, approach_world_m, grasp_world_m, quaternion_wxyz,
                  approach_speed_m_s, descent_speed_m_s):
    return [
        Action("open_gripper", {}),
        Action("move_tcp_pose", {"position_world_m": approach_world_m, "quaternion_wxyz": quaternion_wxyz,
                                 "speed_m_s": approach_speed_m_s, "motion_context": "empty"}),
        Action("move_tcp_pose", {"position_world_m": grasp_world_m, "quaternion_wxyz": quaternion_wxyz,
                                 "speed_m_s": descent_speed_m_s, "motion_context": "empty"}),
        Action("close_gripper", {}),
    ]


def release_actions(*, place_world_m, retreat_world_m, quaternion_wxyz,
                    place_speed_m_s, retreat_speed_m_s):
    return [
        Action("move_tcp_pose", {"position_world_m": place_world_m, "quaternion_wxyz": quaternion_wxyz,
                                 "speed_m_s": place_speed_m_s, "motion_context": "visually_held"}),
        Action("open_gripper", {}),
        Action("move_tcp_pose", {"position_world_m": retreat_world_m, "quaternion_wxyz": quaternion_wxyz,
                                 "speed_m_s": retreat_speed_m_s, "motion_context": "contact_possible"}),
    ]
