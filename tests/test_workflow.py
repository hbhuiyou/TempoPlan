import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from examples.dual_arm_assembly import ArmPlan, DualArmAssemblyPolicy, axial_step
from robot_base.actions import grasp_actions, offset_point, release_actions
from robot_base.adapter import ArmState, InfrastructureError, MotionLimitError
from robot_base.controller import ContinuousController
from robot_base.dual_session import DualRobotSession
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.geometry import rotation
from robot_base.io import sha256, write_json
from robot_base.perception import point_from_pixel
from robot_base.qualification import calibrate, verify_qualification
from robot_base.records import ENDPOINT_RETRY_REQUIRED, TCP_RETRY_REQUIRED, TRACKING_RETRY_REQUIRED
from robot_base.session import Action, RobotSession
from robot_base.testing import SimulatedPlatform, check_adapter_contract


TOOL = {"position_m": [0., 0., .1], "quaternion_wxyz": [1., 0., 0., 0.]}


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.platform = SimulatedPlatform()
        self.arm = ContinuousController(self.platform, TOOL, gripper=self.platform)
        self.events = []
        self.session = RobotSession(self.arm, self.platform, record=self.events.append)

    def test_grounding_returns_current_measurement_and_action_consumes_it(self):
        obs = self.session.observe(["inspection"])
        point = point_from_pixel(obs, "inspection", [2, 2])
        self.assertEqual(point["measurement_id"], obs["measurement_id"])
        self.assertEqual(point["point_world_m"], [0., 0., 1.])
        action = Action("move_relative", {"delta_world_m": [.02, 0, 0]})
        report = self.session.execute(action, measurement_id=point["measurement_id"])
        self.assertTrue(report["success"])
        np.testing.assert_allclose(report["end_tcp_pose"]["position_world_m"], [.02, 0, .1])
        self.assertEqual(report["elapsed_sim_s"], self.platform.sim_time_s())
        self.assertEqual([row["event"] for row in self.events], ["observation", "action"])
        with self.assertRaisesRegex(ValueError, "measurement_id"):
            self.session.execute(action, measurement_id=obs["measurement_id"])

    def test_stale_after_clock_advance_and_observation_must_not_advance_clock(self):
        obs = self.session.observe()
        self.platform.ticks += 1
        with self.assertRaisesRegex(ValueError, "measurement_id"):
            self.session.execute(Action("hold", {"seconds": .1}), measurement_id=obs["measurement_id"])
        capture = self.platform.capture

        def advancing_capture(views):
            self.platform.ticks += 1
            return capture(views)

        self.platform.capture = advancing_capture
        with self.assertRaisesRegex(RuntimeError, "advanced simulation"):
            self.session.observe(["inspection"])

    def test_stable_and_unstable_endpoint_misses_both_allow_recovery(self):
        target = Action("move_tcp_pose", {"position_world_m": [.025, 0., .1],
                                         "quaternion_wxyz": [1., 0., 0., 0.]})
        for joint_speed in (0., .1):
            with self.subTest(joint_speed=joint_speed):
                session = RobotSession(self.arm, self.platform)
                measured = ArmState(np.zeros(3), [1., 0., 0., 0.], joint_speed, [1.])
                with patch.object(self.platform, "read_state", return_value=measured):
                    observation = session.observe()
                    report = session.execute(target, measurement_id=observation["measurement_id"])
                self.assertEqual(report["status"], ENDPOINT_RETRY_REQUIRED)
                self.assertEqual(report["details"]["endpoint_stable"], joint_speed == 0.)
                self.assertFalse(session.action_failed)
                self.assertTrue(session.endpoint_retry_pending)

    def test_settling_timeout_stops_only_the_tcp_action(self):
        read_state = self.platform.read_state

        def moving_joints():
            state = read_state()
            return ArmState(state.ee_position_world_m, state.ee_quaternion_wxyz, .1, state.gripper_opening)

        motion = Action("move_relative", {"delta_world_m": [.005, 0., 0.]})
        observation = self.session.observe()
        with patch.object(self.platform, "read_state", side_effect=moving_joints):
            report, = self.session.execute_plan([motion, Action("close_gripper", {})],
                                                measurement_id=observation["measurement_id"])
        self.assertEqual(report["status"], TCP_RETRY_REQUIRED)
        self.assertEqual(report["stop_reason"], "settle_budget_exhausted")
        self.assertFalse(self.session.action_failed)
        self.assertEqual(self.session.grasp_attempts, 0)
        observation = self.session.observe()
        self.assertTrue(self.session.execute(motion, measurement_id=observation["measurement_id"])["success"])
        self.assertIsNone(self.session.retry_pending)

    def test_limit_preserves_partial_pose_and_skips_later_actions(self):
        self.platform.limit_x = .025
        obs = self.session.observe()
        actions = [Action("move_relative", {"delta_world_m": [.05, 0., 0.]}),
                   Action("close_gripper", {})]
        reports = self.session.execute_plan(actions, measurement_id=obs["measurement_id"])
        self.assertEqual(len(reports), 1)
        report = reports[0]
        self.assertEqual(report["status"], "motion_limit")
        self.assertGreater(report["end_tcp_pose"]["position_world_m"][0], 0.)
        self.assertLessEqual(report["end_tcp_pose"]["position_world_m"][0], .025)
        self.assertEqual(self.platform.opening, 1.)
        self.assertTrue(self.platform.stop_called)
        with self.assertRaisesRegex(RuntimeError, "cannot execute"):
            self.session.execute(Action("hold", {"seconds": .1}))

    def test_action_deadline_stops_before_next_step_and_does_not_modify_original_arm(self):
        session = RobotSession(self.arm, self.platform, deadline_sim_s=2.5 * self.platform.dt)
        obs = session.observe()
        result = session.execute(Action("hold", {"seconds": 1.}), measurement_id=obs["measurement_id"])
        self.assertEqual(result["status"], "time_limit")
        self.assertEqual(self.platform.ticks, 2)
        self.assertTrue(self.platform.stop_called)
        self.arm.hold(self.platform.dt)
        self.assertEqual(self.platform.ticks, 3)

    def test_grasp_sequence_uses_model_waypoints_and_does_not_lift_or_retry(self):
        target = [.012, -.01, .1]
        approach = offset_point(target, [0., -1., 0.], .02)
        plan = grasp_actions(approach_world_m=approach, grasp_world_m=target,
                             quaternion_wxyz=TOOL["quaternion_wxyz"],
                             approach_speed_m_s=.08, descent_speed_m_s=.05)
        obs = self.session.observe()
        report = self.session.execute_plan(plan, measurement_id=obs["measurement_id"])
        self.assertEqual([row["action"] for row in report],
                         ["open_gripper", "move_tcp_pose", "move_tcp_pose", "close_gripper"])
        np.testing.assert_allclose(report[1]["end_tcp_pose"]["position_world_m"], approach)
        np.testing.assert_allclose(report[-1]["end_tcp_pose"]["position_world_m"], target)
        self.assertNotIn("holding_confirmed", report[-1]["details"])
        with self.assertRaisesRegex(ValueError, "measurement_id"):
            self.session.execute(Action("close_gripper", {}), measurement_id=obs["measurement_id"])
        release = release_actions(place_world_m=target, retreat_world_m=[0., -.03, .1],
                                  quaternion_wxyz=TOOL["quaternion_wxyz"],
                                  place_speed_m_s=.05, retreat_speed_m_s=.05)
        obs = self.session.observe()
        reports = self.session.execute_plan(release, measurement_id=obs["measurement_id"])
        self.assertEqual([row["action"] for row in reports], ["move_tcp_pose", "open_gripper", "move_tcp_pose"])
        self.assertTrue(all(row["success"] for row in reports))
        np.testing.assert_allclose(reports[-1]["end_tcp_pose"]["position_world_m"], [0., -.03, .1])

    def test_force_duration_is_clamped_to_the_episode_budget(self):
        session = RobotSession(self.arm, self.platform, force=self.platform, deadline_sim_s=.05)
        obs = session.observe()
        result = session.execute(Action("apply_force", {"direction_world": [0., 1., 0.],
                                                       "force_n": 1., "max_travel_m": .01,
                                                       "max_duration_s": 1.}),
                                 measurement_id=obs["measurement_id"])
        self.assertTrue(result["success"])
        self.assertLessEqual(self.platform.force_command.max_duration_s, .05)

    def test_gripper_receives_remaining_budget_when_supported(self):
        class Budgeted(SimulatedPlatform):
            seen = None

            def set_gripper(self, *, closed, remaining_sim_s=None):
                self.seen = remaining_sim_s
                super().set_gripper(closed=closed, remaining_sim_s=remaining_sim_s)

        platform = Budgeted()
        arm = ContinuousController(platform, TOOL, gripper=platform)
        session = RobotSession(arm, platform, deadline_sim_s=.05, allow_gripper=True)
        obs = session.observe()
        result = session.execute(Action("close_gripper", {"remaining_sim_s": 1.}),
                                 measurement_id=obs["measurement_id"])
        self.assertTrue(result["success"])
        self.assertAlmostEqual(platform.seen, .05)

    def test_optional_force_contact_and_posture_have_explicit_contracts(self):
        self.assertFalse(self.session.capabilities()["contact_sensing"])
        self.assertNotIn("apply_force", self.session.capabilities()["actions"])
        session = RobotSession(self.arm, self.platform, force=self.platform, contacts=self.platform)
        obs = session.observe(include_contacts=True)
        self.assertEqual(obs["contacts"][0]["force_world_n"], [0., 0., 1.])
        force = Action("apply_force", {"direction_world": [0., 3., 0.], "force_n": 1.,
                                       "max_travel_m": .01, "max_duration_s": .2})
        result = session.execute(force, measurement_id=obs["measurement_id"])
        self.assertTrue(result["success"])
        self.assertEqual(self.platform.force_command.direction_world, [0., 1., 0.])
        pose = Action("move_tcp_pose", {"position_world_m": [.01, 0, .1],
                                       "quaternion_wxyz": [1, 0, 0, 0],
                                       "joint_bounds_rad": {"elbow": [.2, .5]}})
        obs = session.observe()
        self.assertTrue(session.execute(pose, measurement_id=obs["measurement_id"])["success"])
        self.assertTrue(all(command.joint_bounds_rad == (("elbow", .2, .5),)
                            for command in self.platform.commands))


class SecondArm(SimulatedPlatform):
    def __init__(self, scene):
        self.scene = scene
        super().__init__(scene.dt)

    def step(self, command):
        super().step(command)
        self.scene.ticks += 1

    def set_gripper(self, *, closed, remaining_sim_s=None):
        super().set_gripper(closed=closed, remaining_sim_s=remaining_sim_s)
        self.scene.ticks += 1


class DualArmTests(unittest.TestCase):
    def setUp(self):
        self.scene = SimulatedPlatform(dt=.01)
        self.peer = SecondArm(self.scene)
        self.arms = {
            name: ContinuousController(adapter, TOOL, gripper=adapter)
            for name, adapter in (("fixture", self.scene), ("assembly", self.peer))
        }
        self.events = []
        self.session = DualRobotSession(
            self.arms, self.scene, allow_gripper={"fixture": True, "assembly": True},
            deadline_sim_s=.03, record=self.events.append,
        )

    def test_both_arms_share_measurement_time_and_failure(self):
        observation = self.session.observe(["inspection"])
        self.assertEqual(set(observation["arms"]), set(self.arms))
        self.assertEqual(self.events[-1]["arms"], observation["arms"])
        action = Action("hold", {"seconds": .02})
        token = observation["measurement_id"]
        self.assertTrue(self.session.execute(action, arm="assembly", measurement_id=token)["success"])
        self.assertEqual(len(self.scene.commands), 0)
        self.assertEqual(len(self.peer.commands), 2)
        with self.assertRaisesRegex(ValueError, "measurement_id"):
            self.session.execute(action, arm="fixture", measurement_id=token)
        token = self.session.observe()["measurement_id"]
        report = self.session.execute(action, arm="fixture", measurement_id=token)
        self.assertEqual(report["status"], "time_limit")
        self.assertAlmostEqual(self.scene.sim_time_s(), .03)
        self.assertEqual([event["arm"] for event in self.events if event["event"] == "action"],
                         ["assembly", "fixture"])
        with self.assertRaisesRegex(RuntimeError, "cannot execute"):
            self.session.execute(action, arm="assembly", measurement_id=self.session.observe()["measurement_id"])

    def test_both_arms_count_grasps_against_the_shared_deadline(self):
        action = Action("close_gripper", {})
        for arm in ("fixture", "assembly", "fixture"):
            report = self.session.execute(action, arm=arm,
                                          measurement_id=self.session.observe(["inspection"])["measurement_id"])
            self.assertTrue(report["success"])
        report = self.session.execute(action, arm="assembly",
                                      measurement_id=self.session.observe(["inspection"])["measurement_id"])
        self.assertEqual(report["status"], "time_limit")
        self.assertEqual(self.session.grasp_attempts, 3)

    def test_tcp_recovery_keeps_shared_deadline_and_platform_limits_terminal(self):
        move = Action("move_tcp_pose", {"position_world_m": [.02, 0., .1],
                                       "quaternion_wxyz": [1., 0., 0., 0.]})
        for limit, expected in ((.00001, "motion_limit"), (None, "time_limit")):
            with self.subTest(status=expected):
                self.scene.reset_state()
                self.scene.limit_x = limit
                session = DualRobotSession(self.arms, self.scene, allow_gripper=dict.fromkeys(self.arms, True),
                                           deadline_sim_s=.03)
                measurement = session.observe()["measurement_id"]
                report = session.execute(move, arm="fixture", measurement_id=measurement)
                self.assertEqual(report["status"], expected)
                self.assertTrue(session.action_failed)
                self.assertFalse(session.endpoint_retry_pending)

    def test_hold_drift_can_recover_on_the_same_arm(self):
        hold = Action("hold", {"seconds": .01})
        step = self.peer.step

        def drift(command):
            step(command)
            self.peer.position[0] += .02

        start = self.session.observe()["measurement_id"]
        with patch.object(self.peer, "step", side_effect=drift):
            stopped = self.session.execute(hold, arm="assembly", measurement_id=start)
        self.assertEqual(stopped["status"], TCP_RETRY_REQUIRED)
        self.assertIn("hold drift", stopped["stop_reason"])
        self.assertFalse(self.session.action_failed)
        self.assertEqual(self.session.retry_arm, "assembly")
        with self.assertRaisesRegex(ValueError, "measurement_id"):
            self.session.execute(hold, arm="assembly", measurement_id=start)
        current = self.session.observe()["measurement_id"]
        with self.assertRaisesRegex(ValueError, "same arm"):
            self.session.execute(hold, arm="fixture", measurement_id=current)
        self.assertTrue(self.session.execute(hold, arm="assembly", measurement_id=current)["success"])
        self.assertIsNone(self.session.retry_pending)
        self.assertAlmostEqual(self.scene.sim_time_s(), .02)

    def test_axial_step_uses_current_tcp_and_world_axis(self):
        action = axial_step(self.session.observe(), arm="assembly", axis_world=[0, 0, 2],
                            turn_rad=np.pi / 2, advance_m=-.01, speed_m_s=.05,
                            angular_speed_rad_s=.3)
        self.assertEqual(action.name, "move_tcp_pose")
        np.testing.assert_allclose(action.parameters["position_world_m"], [0, 0, .09])
        np.testing.assert_allclose(
            rotation(action.parameters["quaternion_wxyz"]) @ [1, 0, 0], [0, 1, 0], atol=1e-10,
        )

    def test_template_stops_after_failed_plan(self):
        seen = []

        def decide(capabilities, observation, feedback):
            seen.append((capabilities, observation, feedback))
            return ArmPlan("fixture", [Action("hold", {"seconds": .1})])

        DualArmAssemblyPolicy(decide, ["inspection"])(self.session)
        self.assertEqual(len(seen), 1)
        self.assertTrue(self.session.action_failed)


class TestingContractTests(unittest.TestCase):
    def test_deadline_simulated_platform_satisfies_the_adapter_contract(self):
        platform = SimulatedPlatform(deadline_s=.75)
        with tempfile.TemporaryDirectory() as directory:
            check_adapter_contract(self, platform, layout_id="practice",
                                   directory=Path(directory), views=("inspection",))
            self.assertEqual(platform.task_deadline_s("practice"), .75)


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)
        self.source = self.root / "frozen_policy.py"
        self.source.write_text("target = 1\n", encoding="utf-8")
        self.platform = SimulatedPlatform()
        self.identity = {"platform": "test", "robot": "arm", "adapter_revision": "1",
                         "configuration": {"asset": "test-v1"}}
        self.arm = ContinuousController(self.platform, TOOL, gripper=self.platform)
        self.qualification = calibrate(
            self.root / "calibration", self.arm, self.platform, self.identity,
            translation_world_m=[.01, 0., 0.], rotation_vector_world_rad=[0., 0., .03],
            speed_m_s=.1, angular_speed_rad_s=.5, position_tolerance_m=.005,
            orientation_tolerance_rad=.02, gripper=True,
        )
        spec = ExperimentSpec(("practice",), ("formal_a", "formal_b"), .5, "goal_verified",
                              {"model": "test-model", "policy": "frozen"},
                              policy_config={"seed": 1}, require_gripper=True)
        self.experiment = Experiment.create(self.root / "run", self.root, spec,
                                            source_files=[self.source], qualification=self.qualification)

    def review(self, observe):
        frame = observe(["inspection"])["cameras"]["inspection"]["rgb"]
        return VisualReview("goal_verified", (str(frame),), "independent")

    def run_episode(self, phase, layout, policy=None, platform=None, arm=None):
        def default_policy(session):
            observation = session.observe(["inspection"])
            action = Action("move_relative", {"delta_world_m": [.015, 0, 0], "speed_m_s": .2,
                                              "motion_context": "empty"})
            self.last_action = session.execute(action, measurement_id=observation["measurement_id"])
            self.saved_session = session

        return self.experiment.run(phase, layout, arm=arm or self.arm, platform=platform or self.platform,
                                   identity=self.identity, policy=policy or default_policy, review=self.review)

    def test_calibration_binds_config_and_evidence(self):
        self.assertTrue(verify_qualification(self.qualification, self.arm, self.identity,
                                             require_gripper=True)["gripper_passed"])
        changed = self.identity | {"configuration": {"asset": "test-v2"}}
        with self.assertRaisesRegex(ValueError, "changed"):
            verify_qualification(self.qualification, self.arm, changed)
        self.qualification.with_name("probes.json").write_text("{}", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "evidence"):
            verify_qualification(self.qualification, self.arm, self.identity)

    def test_dual_template_runs_and_freezes_both_calibrations(self):
        peer = SecondArm(self.platform)
        peer_arm = ContinuousController(peer, TOOL, gripper=peer)
        peer_identity = {**self.identity, "robot": "second arm"}
        peer_certificate = calibrate(
            self.root / "peer_calibration", peer_arm, self.platform, peer_identity,
            translation_world_m=[.01, 0., 0.], rotation_vector_world_rad=[0., 0., .03],
            speed_m_s=.1, angular_speed_rad_s=.5, position_tolerance_m=.005,
            orientation_tolerance_rad=.02, gripper=True,
        )
        reset = self.platform.reset

        def reset_both(layout, directory):
            reset(layout, directory)
            peer.reset_state()

        self.platform.reset = reset_both
        spec = ExperimentSpec(("dev",), ("formal",), .5, "goal_verified",
                              {"model": "test-model"}, require_gripper=True)
        qualifications = {"fixture": self.qualification, "assembly": peer_certificate}
        experiment = Experiment.create(
            self.root / "dual_run", self.root, spec, source_files=[self.source],
            qualification=qualifications,
        )

        def decide(capabilities, observation, feedback):
            self.assertEqual(set(capabilities["arms"]), set(qualifications))
            for name, pose in observation["arms"].items():
                if pose["gripper_opening"] == [1.]:
                    return ArmPlan(name, [Action("close_gripper", {})])
            self.assertEqual(feedback[-1]["arm"], "assembly")
            return None

        options = dict(
            arm={"fixture": self.arm, "assembly": peer_arm},
            identity={"fixture": self.identity, "assembly": peer_identity}, platform=self.platform,
            policy=DualArmAssemblyPolicy(decide, ["inspection"]), review=self.review,
        )
        result = experiment.run("development", "dev", **options)
        self.assertTrue(result["score"]["success_within_original_deadline"])
        frozen = json.loads((experiment.directory / "freeze.json").read_text(encoding="utf-8"))
        for path in qualifications.values():
            self.assertIn(path.relative_to(self.root).as_posix(), frozen["sources"])
            self.assertIn(path.with_name("probes.json").relative_to(self.root).as_posix(), frozen["sources"])
        formal = experiment.run("test", "formal", **options)
        self.assertTrue(formal["score"]["success_within_original_deadline"])

    def test_development_freezes_then_formal_scores_once_with_evidence(self):
        with self.assertRaisesRegex(ValueError, "freeze"):
            self.run_episode("test", "formal_a")
        self.experiment.pause_development("user pause")
        with self.assertRaisesRegex(ValueError, "paused"):
            self.run_episode("development", "practice")
        self.experiment.resume_development()
        development = self.run_episode("development", "practice")
        self.assertTrue(development["score"]["success_within_original_deadline"])
        self.assertEqual((self.root / "run/source_snapshot/frozen_policy.py").read_bytes(),
                         self.source.read_bytes())
        with self.assertRaisesRegex(RuntimeError, "ended"):
            self.saved_session.observe()
        formal = self.run_episode("test", "formal_a")
        self.assertTrue(formal["score"]["success_within_original_deadline"])
        self.assertIn("frame_001.ppm", formal["visual_evidence_sha256"])
        events = (self.root / "run" / formal["run"] / "events.jsonl").read_text(encoding="utf-8").splitlines()
        self.assertEqual([json.loads(line)["event"] for line in events], ["observation", "action", "observation"])
        summary = Experiment(self.root / "run", self.root).summary()
        self.assertEqual((summary["successes"], summary["scored_tests"], summary["incomplete_tests"]), (1, 1, 1))
        self.assertEqual(summary["development_rounds"], 1)
        self.assertEqual(summary["started_tests"], 1)
        self.assertEqual(summary["test_sim_measured_attempts"], 1)
        self.assertEqual(summary["test_sim_s"], formal["elapsed_sim_s"])
        self.assertGreaterEqual(summary["calibration_wall_s"], 0.)
        self.assertEqual(summary["first_test_success"], formal["run"])
        detail = self.experiment.summary(detail=True)
        self.assertEqual([row["layout_id"] for row in detail["test_results"]], ["formal_a"])
        self.assertEqual([row["layout_id"] for row in detail["development_results"]], ["practice"])
        frozen = json.loads((self.experiment.directory / "freeze.json").read_text(encoding="utf-8"))
        self.assertGreater(frozen["frozen_epoch"], 0.)
        with self.assertRaisesRegex(ValueError, "already has a scored attempt"):
            self.run_episode("test", "formal_a")

    def test_evidence_hash_failure_does_not_create_a_first_success(self):
        from unittest.mock import patch
        import robot_base.experiment as module

        original = module.sha256

        def flaky(path):
            if str(path).endswith(".ppm"):
                raise OSError("cannot hash evidence")
            return original(path)

        with patch.object(module, "sha256", side_effect=flaky):
            with self.assertRaisesRegex(RuntimeError, "cannot hash evidence"):
                self.run_episode("development", "practice")
        episode = self.experiment.episodes()[-1]
        self.assertEqual(episode["status"], "infrastructure_error")
        self.assertEqual(episode["failure_category"], "evidence_archive")
        self.assertNotIn("score", episode)
        self.assertIsNone(self.experiment.summary()["first_success"])
        self.assertFalse((self.experiment.directory / "freeze.json").exists())

    def test_event_hash_failure_is_recorded_instead_of_running(self):
        from unittest.mock import patch
        import robot_base.experiment as module

        original = module.sha256

        def flaky(path):
            if str(path).endswith("events.jsonl"):
                raise OSError("cannot hash event log")
            return original(path)

        with patch.object(module, "sha256", side_effect=flaky):
            with self.assertRaisesRegex(RuntimeError, "cannot hash event log"):
                self.run_episode("development", "practice")
        episode = self.experiment.episodes()[-1]
        self.assertEqual(episode["status"], "infrastructure_error")
        self.assertEqual(episode["failure_category"], "evidence_archive")
        self.assertNotEqual(episode["status"], "running")
        self.assertNotIn("events_sha256", episode)
        self.assertNotIn("score", episode)

    def test_missing_event_log_is_unscored_and_can_be_retried(self):
        self.run_episode("development", "practice")
        original_review = self.review

        def remove_log(observe):
            review = original_review(observe)
            Path(review.evidence[0]).with_name("events.jsonl").unlink()
            return review

        self.review = remove_log
        with self.assertRaisesRegex(RuntimeError, "events.jsonl"):
            self.run_episode("test", "formal_a")
        self.assertEqual(self.experiment.summary()["scored_tests"], 0)
        attempt = next(row for row in self.experiment.episodes() if row["layout_id"] == "formal_a")
        self.assertEqual(attempt["failure_category"], "evidence_archive")
        self.review = original_review
        self.assertTrue(self.run_episode("test", "formal_a")["score"]["success_within_original_deadline"])

    def test_policy_config_is_part_of_the_frozen_identity(self):
        from robot_base.experiment import _policy_identity

        def policy(session):
            pass

        self.assertNotEqual(_policy_identity(policy, {"seed": 1}),
                            _policy_identity(policy, {"seed": 2}))

    def test_regrasps_use_fresh_observations_in_one_episode(self):
        def policy(session):
            for attempt in range(3):
                observation = session.observe(["inspection"])
                commands = [Action("open_gripper", {})] if attempt else []
                commands.append(Action("close_gripper", {}))
                for result in session.execute_plan(commands, measurement_id=observation["measurement_id"]):
                    self.assertTrue(result["success"])
                with self.assertRaisesRegex(ValueError, "measurement_id"):
                    session.execute(Action("close_gripper", {}), measurement_id=observation["measurement_id"])

        development = self.run_episode("development", "practice", policy=policy)
        self.assertEqual(development["grasp_attempts"], 3)
        result = self.run_episode("test", "formal_a", policy=policy)
        self.assertTrue(result["score"]["success_within_original_deadline"])
        self.assertEqual(result["grasp_attempts"], 3)
        self.assertEqual(self.experiment.summary()["scored_tests"], 1)

    def test_path_tracking_recovery_requires_a_fresh_observation_and_can_freeze(self):
        move = Action("move_tcp_pose", {"position_world_m": [.03, 0., .1],
                                       "quaternion_wxyz": TOOL["quaternion_wxyz"]})
        retry = Action("move_relative", {"delta_world_m": [.005, 0., 0.],
                                        "motion_context": "empty"})
        close = Action("close_gripper", {})
        step = self.platform.step
        recover = False

        def lag(command):
            step(command)
            self.platform.position[0] = -.05

        def policy(session):
            start = session.observe(["inspection"])["measurement_id"]
            with patch.object(self.platform, "step", side_effect=lag):
                missed, = session.execute_plan([move, close], measurement_id=start)
            self.assertEqual(missed["status"], TRACKING_RETRY_REQUIRED)
            self.assertEqual(session.retry_pending, TRACKING_RETRY_REQUIRED)
            self.assertTrue(self.platform.stop_called)
            self.assertEqual(session.grasp_attempts, 0)
            if not recover:
                return
            with self.assertRaisesRegex(ValueError, "measurement_id"):
                session.execute_plan([retry], measurement_id=start)
            current = session.observe(["inspection"])["measurement_id"]
            with self.assertRaisesRegex(ValueError, "single TCP action"):
                session.execute_plan([retry, close], measurement_id=current)
            corrected = session.execute(retry, measurement_id=current)
            self.assertTrue(corrected["success"])
            self.assertIsNone(session.retry_pending)

        uncorrected = self.run_episode("development", "practice", policy=policy)
        self.assertEqual(uncorrected["failure_category"], TRACKING_RETRY_REQUIRED)
        self.assertIsNone(self.experiment.success_record())

        recover = True
        corrected = self.run_episode("development", "practice", policy=policy)
        self.assertTrue(corrected["score"]["success_within_original_deadline"])
        self.assertEqual(self.experiment.test_ready()["run"], corrected["run"])

        attempt = self.experiment.directory / corrected["run"]
        path = attempt / "events.jsonl"
        events = [json.loads(line) for line in path.read_text().splitlines()]
        missed = next(event for event in events if event.get("status") == TRACKING_RETRY_REQUIRED)
        missed["details"]["path_position_error_m"] = 0.
        path.write_text("".join(json.dumps(event) + "\n" for event in events))
        write_json(attempt / "episode.json", {**corrected, "events_sha256": sha256(path)})
        with self.assertRaisesRegex(ValueError, "path tracking limit was exceeded"):
            self.experiment.test_ready()

    def test_dual_endpoint_correction_requires_new_observation_and_resolves_before_freeze(self):
        peer = SecondArm(self.platform)
        peer_arm = ContinuousController(peer, TOOL, gripper=peer)
        peer_identity = {**self.identity, "robot": "second arm"}
        peer_certificate = calibrate(
            self.root / "endpoint_peer", peer_arm, self.platform, peer_identity,
            translation_world_m=[.01, 0., 0.], rotation_vector_world_rad=[0., 0., .03],
            speed_m_s=.1, angular_speed_rad_s=.5, position_tolerance_m=.005,
            orientation_tolerance_rad=.02, gripper=True,
        )
        self.platform.deadline_s = 6.
        spec = ExperimentSpec(("dev",), ("formal",), 6., "goal_verified", {"model": "test"})
        experiment = Experiment.create(
            self.root / "endpoint_run", self.root, spec, source_files=[self.source],
            qualification={"cap": self.qualification, "tube": peer_certificate},
        )
        move = Action("move_tcp_pose", {"position_world_m": [.025, 0., .1],
                                       "quaternion_wxyz": [1., 0., 0., 0.]})
        relative = Action("move_relative", {"delta_world_m": [.025, 0., 0.]})
        approach_plan = [Action("hold", {"seconds": .05}), relative, Action("close_gripper", {})]
        stop_early = True
        step = self.platform.step

        def obstruct(command):
            step(command)
            self.platform.position[0] = 0.

        def policy(session):
            start = session.observe(["inspection"])["measurement_id"]
            with patch.object(self.platform, "step", side_effect=obstruct):
                held, missed = session.execute_plan(approach_plan, arm="cap", measurement_id=start,
                                                    retry_endpoint=True)
            self.assertTrue(held["success"])
            self.assertEqual(held["plan_id"], missed["plan_id"])
            self.assertEqual(missed["action"], "move_relative")
            self.assertEqual(missed["status"], ENDPOINT_RETRY_REQUIRED)
            self.assertAlmostEqual(missed["details"]["endpoint_error_m"], .025)
            self.assertTrue(self.platform.stop_called)
            self.assertTrue(session.endpoint_retry_pending)
            self.assertEqual(session.endpoint_retry_arm, "cap")
            self.assertEqual(session.grasp_attempts, 0)
            self.assertFalse(session.action_failed)
            if stop_early:
                return
            with self.assertRaisesRegex(ValueError, "measurement_id"):
                session.execute_plan([move], arm="cap", measurement_id=start, retry_endpoint=True)
            current = session.observe(["inspection"])["measurement_id"]
            with self.assertRaisesRegex(ValueError, "same arm"):
                session.execute_plan([move], arm="tube", measurement_id=current, retry_endpoint=True)
            with self.assertRaisesRegex(ValueError, "pending TCP recovery"):
                session.execute(Action("close_gripper", {}), arm="cap", measurement_id=current)
            with self.assertRaisesRegex(ValueError, "single TCP action"):
                session.execute_plan(approach_plan, arm="cap", measurement_id=current, retry_endpoint=True)
            corrected, = session.execute_plan([move], arm="cap", measurement_id=current, retry_endpoint=True)
            self.assertTrue(corrected["success"])
            self.assertFalse(session.endpoint_retry_pending)

        options = dict(arm={"cap": self.arm, "tube": peer_arm},
                       identity={"cap": self.identity, "tube": peer_identity},
                       platform=self.platform, policy=policy, review=self.review)
        uncorrected = experiment.run("development", "dev", **options)
        self.assertEqual(uncorrected["failure_category"], ENDPOINT_RETRY_REQUIRED)
        self.assertFalse(uncorrected["score"]["success_within_original_deadline"])
        self.assertIsNone(experiment.success_record())

        stop_early = False
        corrected = experiment.run("development", "dev", **options)
        self.assertTrue(corrected["score"]["success_within_original_deadline"])
        self.assertEqual(experiment.test_ready()["run"], corrected["run"])
        formal = experiment.run("test", "formal", **options)
        self.assertTrue(formal["score"]["success_within_original_deadline"])
        attempt = experiment.directory / corrected["run"]
        events_file = attempt / "events.jsonl"
        events = events_file.read_text(encoding="utf-8").splitlines()
        missed = next(index for index, line in enumerate(events)
                      if json.loads(line).get("status") == ENDPOINT_RETRY_REQUIRED)
        events_file.write_text("\n".join(events[:missed + 1]) + "\n", encoding="utf-8")
        write_json(attempt / "episode.json", {**corrected, "events_sha256": sha256(events_file)})
        with self.assertRaisesRegex(ValueError, "unresolved endpoint retry"):
            experiment.test_ready()

    def test_frozen_policy_can_choose_different_online_parameters(self):
        distance = .01

        def policy(session):
            observation = session.observe()
            self.last_action = session.execute(Action("move_relative", {
                "delta_world_m": [distance, 0., 0.], "motion_context": "empty",
            }), measurement_id=observation["measurement_id"])

        policy.effective_config = lambda: {"distance": distance}
        self.run_episode("development", "practice", policy=policy)
        distance = .02
        result = self.run_episode("test", "formal_a", policy=policy)
        self.assertTrue(result["score"]["success_within_original_deadline"])
        self.assertEqual(self.last_action["requested"]["delta_world_m"], [.02, 0., 0.])

    def test_legacy_error_with_success_score_is_failed_in_summary_and_detail(self):
        self.run_episode("development", "practice")
        run = "episodes/test/formal_a/attempt_000"
        path = self.experiment.directory / run / "episode.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({
            "run": run, "phase": "test", "layout_id": "formal_a",
            "status": "execution_error", "evaluation_started": True,
            "started_epoch": 1., "evaluation_started_epoch": 1., "finished_epoch": 2.,
            "score": {"success_within_original_deadline": True},
        }), encoding="utf-8")
        summary = self.experiment.summary(detail=True)
        self.assertEqual(summary["successes"], 0)
        row = next(item for item in summary["test_results"] if item["run"] == run)
        self.assertFalse(row["success"])

    def test_formal_episode_rejects_non_boolean_evaluator(self):
        self.run_episode("development", "practice")
        self.platform.evaluate = lambda: {"passed": "false", "reason": "not a bool"}
        with self.assertRaisesRegex(ValueError, "boolean 'passed'"):
            self.run_episode("test", "formal_a")
        attempt = self.experiment.episodes()[-1]
        self.assertEqual(attempt["status"], "execution_error")
        self.assertNotIn("score", attempt)

    def test_startup_failure_is_unscored_and_retryable(self):
        self.run_episode("development", "practice")
        original = self.platform.reset

        def fail_reset(*args, **kwargs):
            raise RuntimeError("startup boom")

        self.platform.reset = fail_reset
        with self.assertRaisesRegex(RuntimeError, "startup boom"):
            self.run_episode("test", "formal_a")
        attempt = self.experiment.episodes()[-1]
        self.assertEqual(attempt["failure_category"], "infrastructure_before_start")
        self.assertFalse(attempt["evaluation_started"])
        summary = self.experiment.summary()
        self.assertEqual((summary["scored_tests"], summary["infrastructure_failures_before_start"]), (0, 1))
        self.platform.reset = original
        result = self.run_episode("test", "formal_a")
        self.assertTrue(result["score"]["success_within_original_deadline"])

    def test_test_ready_requires_a_success_record(self):
        self.assertIsNone(self.experiment.success_record())
        with self.assertRaisesRegex(ValueError, "No verifiable development success"):
            self.experiment.test_ready()
        self.run_episode("development", "practice")
        record = self.experiment.test_ready()
        self.assertTrue(record["run"].endswith("attempt_000"))

    def test_development_is_blocked_after_freeze(self):
        self.run_episode("development", "practice")
        with self.assertRaisesRegex(ValueError, "frozen"):
            self.run_episode("development", "practice")

    def seed_unscored(self, layout, index, category="interrupted"):
        run = f"episodes/test/{layout}/attempt_{index:03d}"
        path = self.experiment.directory / run / "episode.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({
            "run": run, "phase": "test", "layout_id": layout, "status": "execution_error",
            "evaluation_started": True, "started_epoch": 1., "evaluation_started_epoch": 1.,
            "finished_epoch": 2., "failure_category": category, "reason": "operator confirmed",
            "score": {"success_within_original_deadline": False},
        }), encoding="utf-8")

    def test_test_requires_the_success_episode(self):
        self.run_episode("development", "practice")
        (self.experiment.directory / "episodes/development/practice/attempt_000/episode.json").unlink()
        with self.assertRaisesRegex(ValueError, "No verifiable development success"):
            self.run_episode("test", "formal_a")

    def test_test_rejects_changed_success_image_before_reset(self):
        development = self.run_episode("development", "practice")
        image = self.experiment.directory / development["run"] / development["visual_review"]["evidence"][0]
        image.write_bytes(b"changed")
        self.platform.reset = lambda *_: self.fail("The platform must not reset before verifying success evidence")
        with self.assertRaisesRegex(ValueError, "No verifiable development success"):
            self.run_episode("test", "formal_a")

    def test_interrupted_attempt_can_be_rerun_without_counting(self):
        self.run_episode("development", "practice")
        self.seed_unscored("formal_a", 0)
        result = self.run_episode("test", "formal_a")
        self.assertTrue(result["score"]["success_within_original_deadline"])
        summary = self.experiment.summary()
        self.assertEqual((summary["scored_tests"], summary["interrupted_tests"]), (1, 1))
        self.assertEqual(summary["incomplete_tests"], 1)
        self.assertEqual(summary["success_rate"], 1.)

    def test_default_unscored_retry_limit_is_ten(self):
        definition = json.loads((self.experiment.directory / "experiment.json").read_text(encoding="utf-8"))
        self.assertEqual(definition["spec"]["max_unscored_retries"], 10)

    def test_unscored_retry_limit_is_enforced(self):
        self.run_episode("development", "practice")
        for index in range(11):
            self.seed_unscored("formal_a", index)
        with self.assertRaisesRegex(ValueError, "unscored retries"):
            self.run_episode("test", "formal_a")

    def test_freeze_without_recorded_success_is_rejected(self):
        (self.experiment.directory / "freeze.json").write_text(
            json.dumps({"definition_sha256": "0", "sources": {}}), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "development success"):
            self.run_episode("test", "formal_a")

    def test_declared_infrastructure_retry_and_frozen_tamper(self):
        self.run_episode("development", "practice")
        self.platform.infrastructure_failures.add("formal_a")
        self.assertEqual(self.run_episode("test", "formal_a")["status"], "infrastructure_error")
        self.assertEqual(self.experiment.summary()["scored_tests"], 0)
        self.assertEqual(self.run_episode("test", "formal_a")["status"], "completed")
        self.assertEqual(self.experiment.summary()["infrastructure_failures"], 1)
        self.source.write_text("target = 2\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Frozen"):
            self.run_episode("test", "formal_b")

    def test_original_deadline_blocks_long_development_motion(self):
        def long_action(session):
            obs = session.observe()
            self.assertAlmostEqual(obs["remaining_sim_s"], .5)
            result = session.execute(Action("hold", {"seconds": .7}), measurement_id=obs["measurement_id"])
            if result["status"] == "time_limit":
                self.assertLessEqual(result["elapsed_sim_s"], .5 + 1e-9)

        record = self.run_episode("development", "practice", policy=long_action)
        self.assertIsNone(self.experiment.summary()["first_success"])
        self.assertFalse((self.root / "run/freeze.json").exists())
        self.assertFalse(record["score"]["success_within_original_deadline"])
        self.assertLessEqual(record["score"]["elapsed_sim_s"], .5 + 1e-9)
        self.assertEqual(self.experiment.summary()["development_failures_by_category"], {"time_limit": 1})

    def test_platform_deadline_mismatch_stops_before_reset(self):
        self.platform.task_deadline_s = lambda _: .75
        with self.assertRaisesRegex(ValueError, "Original deadline for practice"):
            self.run_episode("development", "practice")
        self.assertEqual(self.platform.layout_ids, [])

    def test_missing_platform_deadline_stops_before_reset(self):
        self.platform.task_deadline_s = None
        with self.assertRaisesRegex(ValueError, "task_deadline_s"):
            self.run_episode("development", "practice")
        self.assertEqual(self.platform.layout_ids, [])

    def test_report_distinguishes_infrastructure_failure_after_start(self):
        self.run_episode("development", "practice")
        evaluate = self.platform.evaluate

        def interrupted_evaluator():
            raise InfrastructureError("lost simulator during evaluation")

        self.platform.evaluate = interrupted_evaluator
        attempt = self.run_episode("test", "formal_a")
        self.assertEqual(attempt["status"], "infrastructure_error")
        self.assertEqual(attempt["failure_category"], "infrastructure_after_start")
        summary = self.experiment.summary()
        self.assertEqual((summary["started_tests"], summary["scored_tests"], summary["successes"]), (1, 0, 0))
        self.assertEqual(summary["test_failures_by_category"], {"infrastructure_after_start": 1})
        self.platform.evaluate = evaluate
        self.assertEqual(self.run_episode("test", "formal_a")["status"], "completed")
        self.assertEqual(self.experiment.summary()["started_tests"], 1)

    def test_refuses_an_unfrozen_policy_before_reset(self):
        self.run_episode("development", "practice")

        def other_policy(session):
            self.fail("unfrozen policy executed")

        with self.assertRaisesRegex(ValueError, "Policy callable"):
            self.run_episode("test", "formal_a", policy=other_policy)
        self.assertEqual(self.platform.layout_ids, ["practice"])

    def test_interrupted_episode_retains_started_attempt(self):
        def interrupted(session):
            raise KeyboardInterrupt("interrupted")

        with self.assertRaises(KeyboardInterrupt):
            self.run_episode("development", "practice", policy=interrupted)
        with self.assertRaisesRegex(ValueError, "interrupted"):
            self.run_episode("development", "practice")
        self.experiment.record_interruption("development", "practice", "simulator confirmed stopped")
        result = self.run_episode("development", "practice")
        self.assertEqual(Path(result["run"]).name, "attempt_001")
        self.assertEqual(self.experiment.summary()["development_rounds"], 2)

    def test_two_simulators_execute_the_same_model_command(self):
        other_platform = SimulatedPlatform(dt=1 / 40)
        other_arm = ContinuousController(other_platform, TOOL, gripper=other_platform)
        other_qualification = calibrate(
            self.root / "calibration2", other_arm, other_platform, self.identity,
            translation_world_m=[.01, 0., 0.], rotation_vector_world_rad=[0., 0., .03],
            speed_m_s=.1, angular_speed_rad_s=.5, position_tolerance_m=.005,
            orientation_tolerance_rad=.02, gripper=True,
        )
        first = self.run_episode("development", "practice")
        first_action = self.last_action
        second = Experiment.create(self.root / "run2", self.root,
                                   ExperimentSpec(("practice",), ("formal_a",), .5, "goal_verified",
                                                  {"model": "test-model"}, require_gripper=True),
                                   source_files=[self.source], qualification=other_qualification)
        self.experiment = second
        self.run_episode("development", "practice", platform=other_platform, arm=other_arm)
        self.assertEqual(first_action["requested"], self.last_action["requested"])
        np.testing.assert_allclose(first_action["end_tcp_pose"]["position_world_m"],
                                   self.last_action["end_tcp_pose"]["position_world_m"])
        self.assertTrue(first["score"]["complete"])
