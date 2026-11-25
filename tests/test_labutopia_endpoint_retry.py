from importlib.util import module_from_spec, spec_from_file_location
from itertools import count
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from robot_base.records import ENDPOINT_RETRY_REQUIRED


ROOT = Path(__file__).resolve().parents[1]


def load_policy(task, **vision):
    spec = spec_from_file_location(f"{task}_policy_test", ROOT / "tasks" / task / "policy.py")
    module = module_from_spec(spec)
    modules = {
        "tasks.shake.vision": SimpleNamespace(held_beaker=vision["held_beaker"],
                                             locate_beaker=vision.get("locate_beaker")),
        "tasks.pour_liquid.vision": SimpleNamespace(locate_rim=vision.get("locate_rim")),
    }
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


def make_session(reports, quaternion=(1., 0., 0., 0.)):
    frames = count()
    session = Mock()
    session.capabilities.return_value = {
        "actions": ["move_tcp_pose", "close_gripper", "open_gripper", "hold"],
        "max_linear_speed_m_s": .25, "max_angular_speed_rad_s": 1.5,
    }
    session.observe.side_effect = lambda views: {
        "measurement_id": str(next(frames)), "remaining_sim_s": 10.,
        "tcp_pose": {"position_world_m": [.25, .18, 1.],
                     "quaternion_wxyz": quaternion},
    }
    session.execute_plan.side_effect = [
        [{"status": status, "success": status == "completed"} for status in plan] for plan in reports
    ]
    return session


class EndpointRetryPolicyTests(unittest.TestCase):
    def test_shake_remeasures_grasp_target_before_closing(self):
        policy = load_policy(
            "shake",
            locate_beaker=lambda observation: {
                "point_world_m": [.25 + .01 * int(observation["measurement_id"]), .02, .84],
            },
            held_beaker=Mock(side_effect=ValueError("Stop after the lift for this test")),
        ).policy
        done = "completed"
        session = make_session(((done, done), (ENDPOINT_RETRY_REQUIRED,), (done,), (done, done)))

        with patch("builtins.print"):
            policy(session)

        calls = session.execute_plan.call_args_list
        self.assertEqual(len(calls), 4)
        first, retry = calls[1:3]
        self.assertEqual([call.kwargs["measurement_id"] for call in (first, retry)], ["1", "2"])
        self.assertTrue(all(call.kwargs["retry_endpoint"] for call in (first, retry)))
        self.assertEqual([call.args[0][0].parameters["position_world_m"][0] for call in (first, retry)],
                         [.26, .27])
        self.assertEqual([action.name for action in calls[3].args[0]], ["close_gripper", "move_tcp_pose"])
        self.assertEqual(calls[3].kwargs["measurement_id"], "3")

    def test_pour_remeasures_receiver_and_tilts_only_after_alignment(self):
        def locate(observation, role):
            if role == "source":
                return {"point_world_m": [.25, .18, .84]}
            return {"point_world_m": [.2 + .01 * int(observation["measurement_id"]), -.3, .84]}

        policy = load_policy("pour_liquid", locate_rim=locate,
                             held_beaker=lambda observation: np.array([.25, .18, .9])).policy
        done = "completed"
        for first in (ENDPOINT_RETRY_REQUIRED, "motion_limit"):
            with self.subTest(first=first):
                session = make_session(((done,) * 5, (first,), (done,), (done,) * 3),
                                       quaternion=(2**-.5, 0., 2**-.5, 0.))
                session.execute.return_value = {"status": done, "success": True}
                with patch("builtins.print"):
                    policy(session)

                calls = session.execute_plan.call_args_list
                if first == "motion_limit":
                    self.assertEqual(len(calls), 2)
                    session.execute.assert_not_called()
                    continue
                self.assertEqual(len(calls), 4)
                approach, corrected = calls[1:3]
                self.assertEqual([call.kwargs["measurement_id"] for call in (approach, corrected)], ["1", "2"])
                self.assertTrue(all(call.kwargs["retry_endpoint"] for call in (approach, corrected)))
                self.assertNotEqual(approach.args[0][0].parameters["position_world_m"],
                                    corrected.args[0][0].parameters["position_world_m"])
                self.assertEqual(session.execute.call_args.kwargs["measurement_id"], "3")
