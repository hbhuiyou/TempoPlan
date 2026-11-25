"""Build explicit cap motions from pixels selected in the current RGB-D views."""

import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.geometry import quaternion, rotation
from robot_base.perception import point_from_pixel


THREAD_PITCH_M = .003
MAX_TURN_DEG = 120
MAX_CENTER_ERROR_M = .005


def _center(observation, selection, reviewed_images):
    view = selection["view"]
    if observation["cameras"][view]["rgb"] not in reviewed_images:
        raise ValueError(f"Review {view} before using it for grounding")
    sample = point_from_pixel(
        observation, view, selection["pixel"], radius=selection.get("radius", 0),
        depth_pixel=selection.get("depth_pixel"), max_spread_m=.008,
    )
    # The caller can correct a visible surface point to the object's axis or rim
    # using the scene's public dimensions and the current inspected image.
    offset = np.asarray(selection.get("offset_world_m", [0, 0, 0]), dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all() or np.linalg.norm(offset) > .020:
        raise ValueError("Center offset must be a finite world vector of at most 20 mm")
    center = np.asarray(sample["point_world_m"]) + offset
    return center, {**sample, "offset_world_m": offset, "center_world_m": center}


def cap_motion(observation, operation, parameters, reviewed_images):
    """Return one TCP target and its grounding evidence for the decision log."""
    if operation not in {"cap_align", "cap_turn"}:
        raise ValueError(f"Unknown cap operation: {operation}")
    cap, cap_evidence = _center(observation, parameters["cap"], reviewed_images)
    rim, rim_evidence = _center(observation, parameters["tube_rim"], reviewed_images)
    pose = observation["arms"]["cap_arm"]
    opening = np.asarray(pose["gripper_opening"], dtype=float)
    if opening.size != 2 or not np.all((opening > .1) & (opening < .9)):
        raise ValueError("Inspect the cap grip before aligning or turning")
    tcp = np.asarray(pose["position_world_m"])
    attitude = rotation(pose["quaternion_wxyz"])

    if operation == "cap_align":
        clearance = float(parameters["clearance_m"])
        if not 0 <= clearance <= .10:
            raise ValueError("Use a nonnegative clearance of at most 100 mm")
        target = tcp + rim - cap + [0, 0, clearance]
        if clearance < .005 and (np.linalg.norm((rim - cap)[:2]) > .008
                                  or abs(target[2] - tcp[2]) > .015):
            raise ValueError("Align above the rim and reobserve before the final descent")
    else:
        degrees = float(parameters["clockwise_deg"])
        if not 0 < degrees <= MAX_TURN_DEG:
            raise ValueError(f"Use a clockwise segment of at most {MAX_TURN_DEG} degrees")
        feed = float(parameters.get("axial_feed_m", THREAD_PITCH_M * degrees / 360))
        if not 0 <= feed <= THREAD_PITCH_M:
            raise ValueError("Axial feed must be between 0 and 3 mm")
        if np.linalg.norm((rim - cap)[:2]) > MAX_CENTER_ERROR_M or abs(rim[2] - cap[2]) > .008:
            raise ValueError("Reobserve or align the cap skirt with the tube rim before turning")
        if np.linalg.norm((cap - tcp)[:2]) > .006:
            raise ValueError("Recenter the grasp or check the cap center before turning")
        if abs(attitude[2, 0]) < .98:
            raise ValueError("Inspect and correct the cap tool's tilt before turning")
        spin = Rotation.from_rotvec([0, 0, -np.deg2rad(degrees)]).as_matrix()
        target = cap + spin @ (tcp - cap) - [0, 0, feed]
        attitude = spin @ attitude

    action = dict(
        name="move_tcp_pose",
        parameters=dict(position_world_m=target.tolist(), quaternion_wxyz=quaternion(attitude),
                        speed_m_s=parameters.get("speed_m_s", .022),
                        angular_speed_rad_s=parameters.get("angular_speed_rad_s", .73),
                        motion_context="visually_held"),
    )
    return action, {"cap": cap_evidence, "tube_rim": rim_evidence}
