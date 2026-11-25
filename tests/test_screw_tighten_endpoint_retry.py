import unittest
from unittest.mock import patch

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

    def test_both_arms_enable_recovery_for_tcp_actions_in_a_plan(self):
        motions = [
            self.move,
            {"name": "move_relative", "parameters": {"delta_world_m": [.001, 0., 0.]}},
            {"name": "rotate_relative", "parameters": {"rotation_vector_world_rad": [0., 0., .02]}},
        ]
        for arm in run.ARM_NAMES:
            for motion in motions:
                with self.subTest(arm=arm, motion=motion["name"]):
                    plan = self.plan(arm=arm, actions=[motion, {"name": "close_gripper"}])
                    self.assertTrue(plan[-1])
        self.assertFalse(self.plan(arm="tube_arm", actions=[{"name": "hold", "parameters": {"seconds": .1}}])[-1])

    def test_after_a_miss_only_the_same_arm_can_submit_a_single_correction(self):
        self.assertTrue(self.plan(arm="tube_arm", actions=[self.move], retry_arm="tube_arm")[-1])
        self.assertEqual(self.plan(operation="observe", retry_arm="tube_arm")[2], [])
        with self.assertRaisesRegex(ValueError, "tube_arm"):
            self.plan(arm="cap_arm", actions=[self.move], retry_arm="tube_arm")
        with self.assertRaisesRegex(ValueError, "single TCP move"):
            self.plan(arm="tube_arm", actions=[self.move, {"name": "close_gripper"}], retry_arm="tube_arm")

    def test_both_cap_operations_opt_in(self):
        with patch.object(run, "cap_motion", return_value=(self.move, {})):
            for operation in ("cap_align", "cap_turn"):
                with self.subTest(operation=operation):
                    self.assertTrue(self.plan(operation=operation, parameters={}, retry_arm="cap_arm")[-1])
