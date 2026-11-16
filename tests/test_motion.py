import unittest
import numpy as np
from robot_base.motion import SmoothGovernor, SettlingMonitor


class PortableMotionPolicyTests(unittest.TestCase):
    def test_good_tracking_preserves_full_rate_and_large_error_slows_smoothly(self):
        g=SmoothGovernor(1/60)
        self.assertEqual(g.update(.002,.003),1.)
        previous=g.rate
        for _ in range(30):
            rate=g.update(.025,.06)
            self.assertGreaterEqual(rate,g.contract.minimum_rate)
            self.assertGreater(rate,0)
            self.assertLessEqual(abs(rate-previous),g.contract.rate_decrease_per_s/60+1e-12)
            previous=rate
        self.assertLess(g.rate,.5)
        for _ in range(100):g.update(.001,.002)
        self.assertEqual(g.rate,1.)

    def test_feedback_rejects_invalid_sensor_errors(self):
        for e in [-1,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):SmoothGovernor(.01).update(e,0)

    def sample(self,m,i,p_error=.009,a_error=.031,grip=None,speed=.002):
        return m.update([p_error,0,0],[1,0,0,0],p_error,a_error,speed,grip or [.4,.4])

    def test_stable_acceptable_residual_does_not_wait_full_two_seconds(self):
        for context in ['empty','contact_possible','visually_held','unknown']:
            m=SettlingMonitor(1/60,context);reason=None
            for i in range(40):
                reason=self.sample(m,i)
                if reason:break
            self.assertIsNotNone(reason);self.assertLess(i/60,.5)

    def test_moving_gripper_or_joints_prevents_loaded_early_exit(self):
        for changing_grip in [True,False]:
            m=SettlingMonitor(1/60,'contact_possible')
            for i in range(40):
                r=self.sample(m,i,grip=[.4+.08*(i%2)] if changing_grip else [.4],speed=.2 if not changing_grip else .001)
                self.assertIsNone(r)

    def test_outside_original_limits_never_becomes_stable_success(self):
        for pe,ae in [(.016,.001),(.001,.081),(.013,.02)]:
            m=SettlingMonitor(1/60,'unknown')
            for i in range(200):self.assertIsNone(self.sample(m,i,p_error=pe,a_error=ae))

    def test_precision_does_not_skip_loaded_stability_window(self):
        empty=SettlingMonitor(1/60,'empty');loaded=SettlingMonitor(1/60,'visually_held')
        self.assertEqual(self.sample(empty,0,p_error=.001,a_error=.001),'precise_pose_reached')
        self.assertIsNone(self.sample(loaded,0,p_error=.001,a_error=.001))

    def test_controller_policy_has_no_joint_count_or_robot_identity_input(self):
        # Different N is reduced by the adapter to maximum normalized joint
        # speed; no seven-axis norm or machine-specific index enters policy.
        for n in [4,6,7,8,12]:
            utilization=float(np.max(np.abs(np.full(n,.01))/np.full(n,2.)))
            m=SettlingMonitor(1/60,'empty')
            for i in range(30):r=self.sample(m,i,speed=utilization)
            self.assertIsNotNone(r)
