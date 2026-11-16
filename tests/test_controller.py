import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.adapter import ArmState
from robot_base.controller import ContinuousController, MotionError
from robot_base.geometry import quaternion


TOOL = {"position_m": [0, 0, .1], "quaternion_wxyz": [1, 0, 0, 0]}


class SimulatedAdapter:
    dt = 1 / 60

    def __init__(self, follow=1., speed_fraction=0.):
        self.position = np.zeros(3)
        self.orientation = [1, 0, 0, 0]
        self.follow = follow
        self.speed_fraction = speed_fraction
        self.stopped = False
        self.commands = []

    def read_state(self):
        return ArmState(self.position.copy(), self.orientation,
                        self.speed_fraction, [1., 1.])

    def step(self, command):
        target = np.asarray(command.ee_position_world_m)
        self.position += (target - self.position) * self.follow
        self.orientation = command.ee_quaternion_wxyz
        self.commands.append(command)

    def stop_motion(self):
        self.stopped = True


class ContinuousControllerTests(unittest.TestCase):
    def test_rotating_tcp_holds_its_origin_with_a_tool_offset(self):
        adapter = SimulatedAdapter()
        controller = ContinuousController(adapter, TOOL)
        initial_position, _ = controller.read_tcp_pose()
        orientation = quaternion(Rotation.from_rotvec([0, .3, 0]).as_matrix())
        result = controller.move_tcp_pose(initial_position, orientation, motion_context="empty")
        final_position, _ = controller.read_tcp_pose()
        np.testing.assert_allclose(final_position, initial_position, atol=1e-10)
        self.assertGreater(np.linalg.norm(adapter.position), .01)
        self.assertTrue(result["settled"])
        self.assertTrue(adapter.stopped)

    def test_tracking_lag_reduces_the_virtual_trajectory_speed(self):
        adapter = SimulatedAdapter(follow=.15)
        controller = ContinuousController(adapter, TOOL)
        result = controller.move_tcp_pose([.18, 0, .1], [1, 0, 0, 0],
                                          speed_m_s=.2, motion_context="empty")
        self.assertLess(min(sample["rate_scale"] for sample in result["samples"]), 1)
        self.assertTrue(result["settled"])
        self.assertTrue(adapter.stopped)

    def test_path_protection_stops_adapter(self):
        adapter = SimulatedAdapter(follow=0.)
        controller = ContinuousController(adapter, TOOL)
        with self.assertRaisesRegex(MotionError, "path position error"):
            controller.move_tcp_pose([.12, 0, .1], [1, 0, 0, 0])
        self.assertTrue(adapter.stopped)

    def test_adapter_failure_stops_motion(self):
        class FailingAdapter(SimulatedAdapter):
            def step(self, command):
                raise RuntimeError("simulator error")

        adapter = FailingAdapter()
        with self.assertRaisesRegex(RuntimeError, "simulator error"):
            ContinuousController(adapter, TOOL).move_tcp_pose([.1, 0, .1], [1, 0, 0, 0])
        self.assertTrue(adapter.stopped)

    def test_contact_waits_even_when_pose_is_exact(self):
        adapter = SimulatedAdapter()
        result = ContinuousController(adapter, TOOL).move_tcp_pose(
            [.01, 0, .1], [1, 0, 0, 0], motion_context="contact_possible"
        )
        self.assertTrue(result["settled"])
        self.assertGreaterEqual(result["settling_s"], .25)

    def test_motion_without_stability_is_reported_as_unsettled(self):
        adapter = SimulatedAdapter(speed_fraction=.5)
        result = ContinuousController(adapter, TOOL).move_tcp_pose(
            [.01, 0, .1], [1, 0, 0, 0], motion_context="contact_possible"
        )
        self.assertFalse(result["settled"])
        self.assertEqual(result["settling_stop_reason"], "settle_budget_exhausted")
        self.assertEqual(result["settling_s"], 2.)
        self.assertTrue(adapter.stopped)

    def test_invalid_speed_is_rejected_before_movement(self):
        adapter = SimulatedAdapter()
        with self.assertRaises(ValueError):
            ContinuousController(adapter, TOOL).move_tcp_pose(
                [.01, 0, .1], [1, 0, 0, 0], speed_m_s=1.
            )
        self.assertEqual(adapter.commands, [])
