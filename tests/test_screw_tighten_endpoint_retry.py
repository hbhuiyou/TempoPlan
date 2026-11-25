import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from robot_base.io import write_json
from robot_base.records import TRACKING_RETRY_REQUIRED
from tasks.screw_tighten import run


class ScrewTightenEndpointRetryTests(unittest.TestCase):
    def setUp(self):
        self.observation = {"measurement_id": "current", "cameras": {"view": {"rgb": "current.png"}}}
        self.capabilities = {"camera_views": list(dict.fromkeys((*run.TABLE_VIEWS, *run.ALIGNMENT_VIEWS)))}
        self.decision = {"measurement_id": "current", "viewed_images": ["current.png"], "reason": "Review TCP"}
        self.move = {"name": "move_tcp_pose",
                     "parameters": {"position_world_m": [0., 0., 1.], "quaternion_wxyz": [1., 0., 0., 0.]}}

    def plan(self, **decision):
        retry_arm = decision.pop("retry_arm", None)
        return run._plan({**self.decision, **decision}, self.observation, self.capabilities,
                         dict.fromkeys(run.ARM_NAMES, 0), retry_arm=retry_arm)

    def test_both_arms_accept_single_tcp_recovery_actions(self):
        motions = [
            self.move,
            {"name": "move_relative", "parameters": {"delta_world_m": [.001, 0., 0.]}},
            {"name": "rotate_relative", "parameters": {"rotation_vector_world_rad": [0., 0., .02]}},
            {"name": "hold", "parameters": {"seconds": .1}},
        ]
        for arm in run.ARM_NAMES:
            for motion in motions:
                with self.subTest(arm=arm, motion=motion["name"]):
                    _, selected_arm, actions, _ = self.plan(arm=arm, actions=[motion], retry_arm=arm)
                    self.assertEqual(selected_arm, arm)
                    self.assertEqual([action.name for action in actions], [motion["name"]])

    def test_after_a_miss_only_the_same_arm_can_submit_a_single_correction(self):
        self.assertEqual(self.plan(arm="tube_arm", actions=[self.move], retry_arm="tube_arm")[1], "tube_arm")
        self.assertEqual(self.plan(operation="observe", retry_arm="tube_arm")[2], [])
        with self.assertRaisesRegex(ValueError, "tube_arm"):
            self.plan(arm="cap_arm", actions=[self.move], retry_arm="tube_arm")
        with self.assertRaisesRegex(ValueError, "single TCP action"):
            self.plan(arm="tube_arm", actions=[self.move, {"name": "close_gripper"}], retry_arm="tube_arm")

    def test_both_cap_operations_can_build_a_recovery_action(self):
        with patch.object(run, "cap_motion", return_value=(self.move, {})):
            for operation in ("cap_align", "cap_turn"):
                with self.subTest(operation=operation):
                    self.assertEqual(len(self.plan(operation=operation, parameters={}, retry_arm="cap_arm")[2]), 1)

    def test_tracking_stop_publishes_the_retry_status_and_original_arm(self):
        with TemporaryDirectory() as directory:
            platform = SimpleNamespace(directory=Path(directory),
                                       task=SimpleNamespace(task_info={"prefix": "Screw the cap"}))
            policy = run.ScrewTightenPolicy(platform)
            session = Mock(retry_pending=None, retry_arm=None, action_failed=False)
            session.capabilities.return_value = self.capabilities
            session.observe.side_effect = [
                {**self.observation, "measurement_id": str(index), "sim_time_s": float(index)}
                for index in range(3)
            ]

            def execute(actions, *, arm, measurement_id):
                self.assertEqual(arm, "tube_arm")
                self.assertEqual([action.name for action in actions], ["move_tcp_pose"])
                if measurement_id == "0":
                    session.retry_pending = TRACKING_RETRY_REQUIRED
                    session.retry_arm = "tube_arm"
                    return [{"arm": arm, "action": "move_tcp_pose", "status": TRACKING_RETRY_REQUIRED,
                             "stop_reason": "Path error", "success": False}]
                self.assertEqual(measurement_id, "1")
                session.retry_pending = session.retry_arm = None
                return [{"arm": arm, "action": "move_tcp_pose", "status": "completed",
                         "stop_reason": None, "success": True}]

            session.execute_plan.side_effect = execute
            for index in range(3):
                decision = {"finish": True} if index == 2 else {"arm": "tube_arm", "actions": [self.move]}
                write_json(policy.channel / f"decision_{index:03d}.json",
                           {**self.decision, **decision, "measurement_id": str(index)})
            with patch("builtins.print"):
                policy(session)

            observation = json.loads((policy.channel / "observation_001.json").read_text())
            self.assertEqual(observation["tcp_retry_status"], TRACKING_RETRY_REQUIRED)
            self.assertEqual(observation["tcp_retry_arm"], "tube_arm")
            self.assertEqual(session.execute_plan.call_count, 2)
