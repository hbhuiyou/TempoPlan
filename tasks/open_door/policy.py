"""Measure, pinch and swing a visible native door using Base TCP actions."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.agent_channel import AgentPolicy, exchange_files
from robot_base.experiment import VisualReview
from robot_base.geometry import quaternion
from robot_base.io import json_default
from robot_base.records import TCP_RETRY_STATUSES
from robot_base.session import Action
from tasks.open_door.protocol import SPEC, VIEWS
from tasks.open_door.vision import locate_closed_door, panel_angle


class OpenDoorPolicy(AgentPolicy):
    def __init__(self, reference=None):
        super().__init__(self._exchange, VIEWS)
        self.reference = reference
        self.initial = None
        self.door = None
        self.released = False
        self.capabilities = None
        self.previous_feedback = None
        self.decision_index = 0

    @staticmethod
    def _exchange(name, request):
        image = request["observation"]["cameras"][VIEWS[1]]["rgb"]
        directory = Path(image).parent / "agent"
        directory.mkdir(exist_ok=True)
        return exchange_files(directory, name, request, timeout_s=300.)

    @staticmethod
    def _note(observation, decision, **values):
        rgb = observation["cameras"][VIEWS[1]]["rgb"]
        path = Path(rgb).with_name("door_decisions.jsonl")
        with path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({"measurement_id": observation["measurement_id"],
                                     "sim_time_s": observation["sim_time_s"],
                                     "decision": decision, **values}, default=json_default) + "\n")

    def _act(self, session, observation, proposal, stage):
        reply = self._reply(
            f"decision_{self.decision_index:03d}", observation,
            stage=stage, capabilities=self.capabilities, reference=self.reference,
            previous_feedback=self.previous_feedback, proposed_action=vars(proposal),
        )
        self.decision_index += 1
        actions = reply.get("actions")
        if reply.get("finish") is True and not actions:
            self._note(observation, "agent_stop", stage=stage, reason=reply["reason"],
                       viewed_images=reply["viewed_images"])
            return {"success": False, "status": "agent_stop"}
        if not isinstance(actions, list) or len(actions) != 1 or not isinstance(actions[0], dict):
            raise ValueError("Open Door requires one action or a finish decision")
        selected = actions[0]
        parameters = selected.get("parameters")
        if (selected.get("name") != proposal.name or not isinstance(parameters, dict)
                or parameters.keys() != proposal.parameters.keys()):
            raise ValueError("Select the proposed stage's action and supply its parameters")
        if parameters.get("motion_context") != proposal.parameters.get("motion_context"):
            raise ValueError("Preserve the task stage's motion context")
        self._note(observation, "agent_action", stage=stage, action=selected,
                   reason=reply["reason"], viewed_images=reply["viewed_images"])
        feedback = session.execute(Action(proposal.name, parameters),
                                   measurement_id=observation["measurement_id"])
        self.previous_feedback = {
            key: feedback[key] for key in
            ("action", "status", "success", "stop_reason", "end_tcp_pose")
        }
        return feedback

    def _motion(self, session, observation, stage, plan):
        for retry in range(1 + SPEC["policy_config"]["max_recoveries_per_action"]):
            try:
                action = plan(observation)
            except ValueError as exc:
                self._note(observation, "motion_target_unavailable", reason=str(exc))
                return False
            feedback = self._act(session, observation, action, stage)
            if feedback["success"] or feedback["status"] not in TCP_RETRY_STATUSES:
                return feedback["success"]
            if retry < SPEC["policy_config"]["max_recoveries_per_action"]:
                observation = session.observe(VIEWS)
                self._note(observation, "recover_tcp", previous_stop=feedback["stop_reason"])
        return False

    @staticmethod
    def _pose(point, yaw, speed, context):
        orientation = Rotation.from_euler("z", yaw, degrees=True) * Rotation.from_euler("y", 110, degrees=True)
        return Action("move_tcp_pose", {"position_world_m": np.asarray(point).tolist(),
                                       "quaternion_wxyz": quaternion(orientation.as_matrix()),
                                       "speed_m_s": speed, "angular_speed_rad_s": 1.35,
                                       "motion_context": context})

    def _approach(self, observation, offset, speed):
        door = locate_closed_door(observation)
        target = door.handle + [offset, 0., 0.]
        self._note(observation, "approach_observed_handle", target=target.tolist(), anchor=door.pixel)
        return self._pose(target, 0., speed, "empty")

    def _pull(self, observation, start, increment, requested_end):
        door = self.door
        angle = panel_angle(observation, door)
        sign = np.sign(door.geometry.hinge_to_handle_y_m)
        command = sign * min(requested_end, max(0., sign * angle) + increment)
        target = door.swing(start, command)
        self._note(observation, "pull_along_hinge", panel_angle_deg=angle, target_angle_deg=command,
                   target=target.tolist(), hinge=door.hinge.tolist())
        return self._pose(target, command, .10, "contact_possible")

    def _retreat(self, observation):
        angle = panel_angle(observation, self.door)
        current = np.array(observation["tcp_pose"]["position_world_m"])
        away = Rotation.from_euler("z", angle, degrees=True).apply([-.105, 0., .025])
        target = current + away
        self._note(observation, "retreat_from_open_panel", target=target.tolist(), panel_angle_deg=angle)
        return self._pose(target, angle, .18, "empty")

    def __call__(self, session):
        supported = session.capabilities()
        self.capabilities = supported
        required = {"move_tcp_pose", "open_gripper", "close_gripper", "hold"}
        if not required.issubset(supported["actions"]):
            raise ValueError("Open Door requires Cartesian motion and a qualified gripper")
        self.initial = session.observe(VIEWS)
        self._note(self.initial, "select_observed_handle", reference=self.reference,
                   method="side approach, short grip check, then door-plane feedback",
                   risks=["handle occlusion", "lost grip", "TCP travel limit"])
        try:
            self.door = locate_closed_door(self.initial)
        except ValueError as exc:
            self._note(self.initial, "handle_unavailable", reason=str(exc))
            return

        opened = self._act(session, self.initial, Action("open_gripper", {}), "open_for_approach")
        if not opened["success"]:
            return

        grip = self.door.geometry.grip_inset_m
        for attempt in range(SPEC["policy_config"]["max_grasp_attempts"]):
            observed = session.observe(VIEWS)
            if not self._motion(session, observed, "approach_handle",
                                lambda obs: self._approach(obs, -.070, .22)):
                return
            observed = session.observe(VIEWS)
            inset = grip + .007 * attempt
            if not self._motion(session, observed, "align_grasp",
                                lambda obs: self._approach(obs, inset, .095)):
                return
            observed = session.observe(VIEWS)
            close = self._act(session, observed, Action("close_gripper", {}), "grasp_handle")
            if not close["success"]:
                return
            start = np.array(observed["tcp_pose"]["position_world_m"])
            observed = session.observe(VIEWS)
            if not self._motion(session, observed, "verify_grasp",
                                lambda obs: self._pull(obs, start, 8., 8.)):
                return
            observed = session.observe(VIEWS)
            try:
                moved = abs(panel_angle(observed, self.door)) >= 4.
            except ValueError:
                moved = False
            self._note(observed, "check_grip_by_panel_motion", moved=bool(moved),
                       finger_opening=close["details"]["normalized_opening_per_joint"])
            if moved:
                break
            opened = self._act(session, observed, Action("open_gripper", {}), "release_for_retry")
            if not opened["success"] or observed["remaining_sim_s"] < 6.:
                return
        else:
            return

        lever = np.linalg.norm(self.door.handle[:2] - self.door.hinge[:2])
        # Set the last segment from the observed lever arm with clearance
        # above the native 12 cm displacement criterion.
        opening_degrees = float(np.ceil(np.rad2deg(2. * np.arcsin(.145 / (2. * lever)))))
        for _ in range(4):
            observed = session.observe(VIEWS)
            try:
                angle = abs(panel_angle(observed, self.door))
            except ValueError as exc:
                self._note(observed, "panel_unavailable", reason=str(exc))
                return
            if angle >= opening_degrees - 1.:
                break
            if not self._motion(session, observed, "swing_door",
                                lambda obs: self._pull(obs, start, 10., opening_degrees)):
                return

        observed = session.observe(VIEWS)
        release = self._act(session, observed, Action("open_gripper", {}), "release_handle")
        if not release["success"]:
            return
        self.released = True
        observed = session.observe(VIEWS)
        # Anchor the retreat on the release pose so recovery keeps its destination.
        release_pose = observed["tcp_pose"]
        if not self._motion(session, observed, "withdraw",
                            lambda obs: self._retreat({**obs, "tcp_pose": release_pose})):
            return
        observed = session.observe(VIEWS)
        self._motion(session, observed, "stabilize", lambda _: Action("hold", {"seconds": .85}))

    def review(self, observe):
        final = observe(VIEWS)
        evidence = tuple(observation["cameras"][view]["rgb"]
                         for observation in (self.initial, final) if observation is not None
                         for view in VIEWS)
        verdict = "door_or_tool_clearance_unverified"
        if self.door is not None:
            try:
                angle = panel_angle(final, self.door)
                handle = self.door.swing(self.door.handle, angle)
                travelled = np.linalg.norm(handle - self.door.handle)
                clearance = np.linalg.norm(handle - final["tcp_pose"]["position_world_m"])
                self._note(final, "final_rgbd_review", signed_angle_deg=angle,
                           observed_travel_m=float(travelled), tool_clearance_m=float(clearance),
                           gripper_released=self.released)
                if self.released and travelled > .12 and clearance > .055:
                    verdict = SPEC["required_verdict"]
            except ValueError as exc:
                self._note(final, "final_vision_unavailable", reason=str(exc))
        reply = self._reply("review", final, initial_images=evidence[:-len(VIEWS)],
                            geometric_verdict=verdict, previous_feedback=self.previous_feedback)
        proposed = reply.get("verdict")
        if proposed not in (SPEC["required_verdict"], "door_or_tool_clearance_unverified"):
            raise ValueError("Provide an explicit Open Door visual verdict")
        if proposed != SPEC["required_verdict"]:
            verdict = proposed
        self._note(final, "agent_review", verdict=verdict, reason=reply["reason"],
                   viewed_images=reply["viewed_images"])
        return VisualReview(verdict, evidence, self.review_source)
