"""Zero-shot RGB-D policy for grasp, transport, tip and upright recovery."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.experiment import VisualReview
from robot_base.geometry import quaternion, rotation
from robot_base.session import Action
from tasks.endpoint import execute_tcp_plan
from tasks.shake.vision import held_beaker

from tasks.pour_liquid.vision import locate_rim

CASE_MEMORY = {"success_cases": [], "failure_cases": []}
DECISION_TRACE_PATH = None


def configure_case_memory(memory, decision_trace_path):
    """Install the predeclared rolling case references for this episode."""
    global CASE_MEMORY, DECISION_TRACE_PATH
    CASE_MEMORY = memory
    DECISION_TRACE_PATH = Path(decision_trace_path)


def _case_based_parameters():
    success_cases = CASE_MEMORY.get("success_cases", [])
    failure_cases = CASE_MEMORY.get("failure_cases", [])
    primary = success_cases[-1] if success_cases else None
    relevant = [case for case in failure_cases
                if case.get("evaluator", {}).get("phase") == "pouring"
                and not case.get("evaluator", {}).get("pour_complete")]
    # The comparable development success supplies the action structure and baseline.
    # A repeated native failure after reaching the pour phase is a risk signal to
    # increase tilt modestly; positions continue to come from this episode's RGB-D.
    baseline_tilt = float((primary or {}).get("decision_parameters", {}).get("tilt_deg", 78.0))
    tilt = min(84.0, baseline_tilt + (2.0 if relevant else 0.0))
    return {
        "primary_success_case": primary.get("case_id") if primary else None,
        "failure_risk_cases": [case.get("case_id") for case in relevant[-3:]],
        "parameters": {
            "grasp_below_rim_m": .025,
            "clearance_m": .075,
            "lift_m": .145,
            "tip_offset_m": .018,
            "tip_height_m": .135,
            "tilt_deg": tilt,
            "pour_hold_s": .25,
            "return_hold_s": 1.5,
        },
        "reason": (
            "Reuse the latest confirmed success action pattern; increase tilt by 2 degrees "
            "only when a prior native failure reached pouring without completing tilt. "
            "Recompute all beaker and TCP coordinates from this episode's RGB-D."
        ),
    }


def _write_decision_trace(payload):
    if DECISION_TRACE_PATH is None:
        return
    DECISION_TRACE_PATH.parent.mkdir(parents=True, exist_ok=True)
    DECISION_TRACE_PATH.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n",
                                   encoding="utf-8")


def policy(session):
    case_decision = _case_based_parameters()
    params = case_decision["parameters"]
    capabilities = session.capabilities()
    if not {"move_tcp_pose", "open_gripper", "close_gripper", "hold"} <= set(capabilities["actions"]):
        raise RuntimeError("Pour Liquid requires Cartesian and gripper actions")
    views = ("overhead", "camera_1")
    observation = session.observe(views)
    try:
        source = locate_rim(observation, "source")
        receiver = locate_rim(observation, "receiver")
    except ValueError as exc:
        print(f"POUR_LOCALIZATION {exc}", flush=True)
        return

    start = rotation(observation["tcp_pose"]["quaternion_wxyz"])
    approach = start[:, 2].copy()
    approach[2] = 0.
    approach /= np.linalg.norm(approach)
    vertical = np.array([0., 0., 1.])
    upright = np.column_stack((vertical, np.cross(approach, vertical), approach))
    decision_trace = {
        **case_decision,
        "observed_source_rim_m": source["point_world_m"],
        "observed_receiver_rim_m": receiver["point_world_m"],
        "selected_actions": ["open", "side_grasp", "lift_and_confirm", "move_to_receiver",
                             "tilt", "hold", "return_upright", "hold"],
    }
    _write_decision_trace(decision_trace)

    def move(point, attitude, speed, context):
        return Action("move_tcp_pose", {
            "position_world_m": np.asarray(point).tolist(), "quaternion_wxyz": quaternion(attitude),
            "speed_m_s": min(speed, capabilities["max_linear_speed_m_s"]),
            "angular_speed_rad_s": min(1.0, capabilities["max_angular_speed_rad_s"]),
            "motion_context": context,
        })

    def grasp_plan(rim):
        grasp = np.asarray(rim["point_world_m"]) - [0., 0., params["grasp_below_rim_m"]]
        clear = grasp - params["clearance_m"] * approach
        lift = grasp + [0., 0., params["lift_m"]]
        return [
            Action("open_gripper", {}), move(clear, upright, .10, "empty"),
            move(grasp, upright, .10, "contact_possible"), Action("close_gripper", {}),
            move(lift, upright, .11, "contact_possible"),
        ]

    def recover_grasp(current, actions, index):
        if index == len(actions) - 1:
            held_beaker(current)
            return actions
        return grasp_plan(locate_rim(current, "source"))

    grasp = grasp_plan(source)
    print("POUR_DECISION " + json.dumps({
        "stage": "grasp", "source": source, "receiver": receiver,
        "grasp_m": grasp[2].parameters["position_world_m"],
        "case_decision": case_decision,
        "reference": "LabUtopia PickPour uses a side approach. Development confirmed visual lift verification.",
        "risk": "Check retained beaker before transfer",
    }), flush=True)
    if not execute_tcp_plan(session, grasp, observation, views, replan=recover_grasp):
        return

    def locate_pour_target(current):
        body = held_beaker(current)
        receiver_rim = np.asarray(locate_rim(current, "receiver")["point_world_m"])
        tcp = np.asarray(current["tcp_pose"]["position_world_m"])
        if np.linalg.norm(body[:2] - tcp[:2]) > .045:
            raise ValueError("The source beaker is no longer aligned with the gripper")
        direction = receiver_rim[:2] - body[:2]
        distance = np.linalg.norm(direction)
        if distance <= 1e-6:
            raise ValueError("No horizontal pour approach direction is visible")
        direction /= distance
        axis = approach * np.sign(np.dot(np.cross(approach, vertical)[:2], direction))
        tip = receiver_rim + np.r_[-params["tip_offset_m"] * direction, params["tip_height_m"]]
        decision_trace.update({"observed_receiver_rim_m": receiver_rim.tolist(),
                               "observed_held_body_m": body.tolist(),
                               "tilt_axis": axis.tolist(), "pour_tcp_m": tip.tolist()})
        _write_decision_trace(decision_trace)
        print("POUR_DECISION " + json.dumps({
            "stage": "pour_alignment", "measurement_id": current["measurement_id"],
            "body_m": body.tolist(), "receiver_rim_m": receiver_rim.tolist(),
            "pour_tcp_m": tip.tolist(), "tilt_axis": axis.tolist(),
            "remaining_sim_s": current["remaining_sim_s"],
        }), flush=True)
        return tip, axis, direction

    observation = session.observe(views)
    try:
        tip, axis, direction = locate_pour_target(observation)
    except ValueError as exc:
        print(f"POUR_ALIGNMENT {exc}", flush=True)
        return

    def realign(current, _actions, _index):
        nonlocal tip, axis, direction
        tip, axis, direction = locate_pour_target(current)
        return [move(tip, upright, .13, "visually_held")]

    if not execute_tcp_plan(session, [move(tip, upright, .13, "visually_held")],
                            observation, views, replan=realign):
        return

    def recover_tilt_or_return(current, actions, index):
        nonlocal tip
        cup_down = -rotation(current["tcp_pose"]["quaternion_wxyz"])[:, 0]
        held_beaker(current, cup_down_world=cup_down)
        action = actions[index]
        if action.name == "hold":
            return actions
        rim = np.asarray(locate_rim(current, "receiver")["point_world_m"])
        tip = rim + np.r_[-params["tip_offset_m"] * direction, params["tip_height_m"]]
        corrected = Action(action.name, {**action.parameters, "position_world_m": tip.tolist()})
        return [*actions[:index], corrected, *actions[index + 1:]]

    observation = session.observe(views)
    tilted = Rotation.from_rotvec(np.radians(params["tilt_deg"]) * axis).as_matrix() @ upright
    if not execute_tcp_plan(session, [move(tip, tilted, .24, "visually_held")],
                            observation, views, replan=recover_tilt_or_return):
        return
    observation = session.observe(views)
    execute_tcp_plan(session, [
        Action("hold", {"seconds": params["pour_hold_s"]}),
        move(tip, upright, .13, "visually_held"),
        Action("hold", {"seconds": params["return_hold_s"]}),
    ], observation, views, replan=recover_tilt_or_return)


def review(observe):
    observation = observe(("overhead", "camera_1"))
    try:
        body = held_beaker(observation)
        receiver = np.asarray(locate_rim(observation, "receiver")["point_world_m"])
        tool_x = rotation(observation["tcp_pose"]["quaternion_wxyz"])[:, 0]
        verified = (np.linalg.norm(body[:2] - receiver[:2]) < .11
                    and body[2] > receiver[2] + .025 and tool_x[2] > .9)
    except ValueError:
        verified = False
    paths = tuple(Path(frame["rgb"]).name for frame in observation["cameras"].values())
    return VisualReview("upright_source_held_near_receiver" if verified else "unverified",
                        paths, "self_reviewed")
