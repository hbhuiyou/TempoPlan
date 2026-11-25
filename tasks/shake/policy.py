"""Observation-driven overhead grasp, lateral shake and held finish."""
import json
from pathlib import Path

import numpy as np

from robot_base.experiment import VisualReview
from robot_base.geometry import quaternion, rotation
from robot_base.session import Action

from tasks.endpoint import execute_tcp_plan
from tasks.shake.vision import held_beaker, locate_beaker


def policy(session):
    capabilities = session.capabilities()
    if not {"move_tcp_pose", "close_gripper", "open_gripper", "hold"} <= set(capabilities["actions"]):
        raise RuntimeError("Shake requires Cartesian and gripper actions")
    view = ("overhead",)
    held_views = ("camera_1", "overhead")
    observation = session.observe(view)
    try:
        grounding = locate_beaker(observation)
        target = np.asarray(grounding["point_world_m"]) - [0., 0., .031]
    except ValueError as exc:
        print(f"Localizing beaker: {exc}", flush=True)
        return

    # Approach along the observed rim normal. Preserve the current wrist
    # yaw while aligning tool Z with the table's downward unit axis.
    current_orientation = observation["tcp_pose"]["quaternion_wxyz"]
    horizontal = rotation(current_orientation)[:, 0].copy()
    horizontal[2] = 0.
    horizontal /= np.linalg.norm(horizontal)
    lateral = np.array([-horizontal[1], horizontal[0], 0.])
    orientation = quaternion(np.column_stack((horizontal, -lateral, [0., 0., -1.])))
    speed = min(.15, capabilities["max_linear_speed_m_s"])
    angular = min(.6, capabilities["max_angular_speed_rad_s"])

    def move(point, context="empty", speed_m_s=speed, attitude=orientation):
        return Action("move_tcp_pose", {
            "position_world_m": np.asarray(point).tolist(), "quaternion_wxyz": attitude,
            "speed_m_s": speed_m_s, "angular_speed_rad_s": angular, "motion_context": context,
        })

    print("SHAKE_DECISION " + json.dumps({
        "stage": "grasp", "grounding": grounding, "target_world_m": target.tolist(),
        "approach_direction_world": [0., 0., -1.],
        "risk_checks": ["bounded approach", "verify lift visually before shaking"],
    }), flush=True)
    def approach(point):
        return [Action("open_gripper", {}), move(point + [0., 0., .20], speed_m_s=.10)]

    def reapproach(current, _actions, _index):
        point = np.asarray(locate_beaker(current)["point_world_m"]) - [0., 0., .031]
        return approach(point)

    if not execute_tcp_plan(session, approach(target), observation, view, replan=reapproach):
        return

    def grasp_position(current, _actions=None, _index=None):
        nonlocal target
        target = np.asarray(locate_beaker(current)["point_world_m"]) - [0., 0., .031]
        return [move(target, "contact_possible", .07)]

    def confirm_held(current, actions, _index):
        held_beaker(current)
        return actions

    observation = session.observe(view)
    try:
        descent = grasp_position(observation)
    except ValueError as exc:
        print(f"Localizing grasp endpoint: {exc}", flush=True)
        return
    if not execute_tcp_plan(session, descent, observation, view, replan=grasp_position):
        return

    lift = target + [0., 0., .18]
    observation = session.observe(view)
    if not execute_tcp_plan(session, [
        Action("close_gripper", {}), move(lift, "contact_possible", .09),
    ], observation, held_views, replan=confirm_held):
        return

    observation = session.observe(held_views)
    try:
        actual = held_beaker(observation)
    except ValueError as exc:
        print(f"Visual lift check: {exc}", flush=True)
        return
    if np.linalg.norm(actual[:2] - lift[:2]) > .06:
        return

    anchor = np.asarray(observation["tcp_pose"]["position_world_m"])
    span = min(.065, (.19 - abs(anchor[1])) / 1.1)
    if span < .055:
        return
    first = -1 if np.dot(actual[:2] - [.28, 0.], lateral[:2]) > 0. else 1
    shake = [move(anchor + first * sign * span * lateral, "visually_held", .10)
             for sign in (1, -1, 1, -1, 1)]
    shake.extend([move(anchor, "visually_held", .10), Action("hold", {"seconds": 1.25})])
    print("SHAKE_DECISION " + json.dumps({
        "stage": "shake", "measurement_id": observation["measurement_id"],
        "observed_body_world_m": actual.tolist(), "anchor_world_m": anchor.tolist(),
        "span_m": span, "first_direction": first,
    }), flush=True)
    execute_tcp_plan(session, shake, observation, held_views, replan=confirm_held)


def review(observe):
    observation = observe(("overhead", "camera_1"))
    try:
        held_beaker(observation)
        verified = True
    except ValueError:
        verified = False
    paths = tuple(Path(frame["rgb"]).name for frame in observation["cameras"].values())
    return VisualReview("beaker_held" if verified else "beaker_unverified", paths, "self_reviewed")
