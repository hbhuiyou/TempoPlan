import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.adapter import ArmState, MotionLimitError
from robot_base.controller import ContinuousController, PathTrackingError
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
        with self.assertRaisesRegex(PathTrackingError, "path position error") as failure:
            controller.move_tcp_pose([.12, 0, .1], [1, 0, 0, 0])
        details = failure.exception.details
        self.assertEqual(details["path_position_limit_m"], .04)
        self.assertGreater(details["path_position_error_m"], .04)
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

    def test_model_selected_translation_keeps_the_current_orientation(self):
        adapter = SimulatedAdapter()
        adapter.orientation = quaternion(Rotation.from_rotvec([0, .3, 0]).as_matrix())
        arm = ContinuousController(adapter, TOOL)
        original_position, original_orientation = arm.read_tcp_pose()
        delta = np.asarray([.025, -.02, .01])
        result = arm.move_relative(delta, speed_m_s=.05, motion_context="empty")
        position, orientation = arm.read_tcp_pose()
        np.testing.assert_allclose(position, np.asarray(original_position) + delta, atol=1e-9)
        np.testing.assert_allclose(orientation, original_orientation, atol=1e-9)
        self.assertTrue(result["settled"])

    def test_relative_rotation_uses_world_axes_and_preserves_tcp_position(self):
        adapter = SimulatedAdapter()
        initial_rotation = Rotation.from_rotvec([.4, 0., 0.])
        adapter.orientation = quaternion(initial_rotation.as_matrix())
        arm = ContinuousController(adapter, TOOL)
        original_position, _ = arm.read_tcp_pose()
        arm.rotate_relative([0., 0., .3], motion_context="empty")
        position, orientation = arm.read_tcp_pose()
        expected = Rotation.from_rotvec([0., 0., .3]) * initial_rotation
        np.testing.assert_allclose(position, original_position, atol=1e-9)
        np.testing.assert_allclose(orientation, quaternion(expected.as_matrix()), atol=1e-9)

    def test_hold_sends_the_same_measured_pose_with_zero_feedforward(self):
        adapter = SimulatedAdapter()
        arm = ContinuousController(adapter, TOOL)
        result = arm.hold(2.5 * adapter.dt)
        self.assertEqual(result["steps"], 3)
        self.assertAlmostEqual(result["hold_s"], 3 * adapter.dt)
        for command in adapter.commands:
            self.assertEqual(command.ee_position_world_m, [0., 0., 0.])
            self.assertEqual(command.linear_velocity_world_m_s, (0., 0., 0.))
            self.assertEqual(command.angular_velocity_world_rad_s, (0., 0., 0.))
        self.assertTrue(adapter.stopped)

    def test_platform_limit_is_reported_and_stops_the_arm(self):
        class LimitedAdapter(SimulatedAdapter):
            def step(self, command):
                raise MotionLimitError("workspace boundary")

        adapter = LimitedAdapter()
        with self.assertRaisesRegex(MotionLimitError, "workspace boundary"):
            ContinuousController(adapter, TOOL).move_relative([.01, 0., 0.])
        self.assertTrue(adapter.stopped)

    def test_optional_gripper_reports_measured_opening(self):
        class AdapterWithGripper(SimulatedAdapter):
            def __init__(self):
                super().__init__()
                self.opening = 1.

            def set_gripper(self, *, closed, remaining_sim_s=None):
                self.opening = .4 if closed else 1.

            def read_state(self):
                state = super().read_state()
                return ArmState(state.ee_position_world_m, state.ee_quaternion_wxyz,
                                state.max_joint_speed_fraction, [self.opening])

        adapter = AdapterWithGripper()
        arm = ContinuousController(adapter, TOOL, gripper=adapter)
        self.assertIn("close_gripper", arm.capabilities()["actions"])
        self.assertEqual(arm.close_gripper()["normalized_opening_per_joint"], [.4])
        self.assertEqual(arm.open_gripper()["normalized_opening_per_joint"], [1.])
        self.assertEqual(adapter.commands, [])
        arm_only = ContinuousController(adapter, TOOL)
        self.assertNotIn("close_gripper", arm_only.capabilities()["actions"])
        with self.assertRaises(NotImplementedError):
            arm_only.close_gripper()
