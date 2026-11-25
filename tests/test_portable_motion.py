import unittest
import tempfile
import json
from pathlib import Path
import numpy as np
from platform_adapter.cross_robot.motion import MotionContract,SmoothGovernor,SettlingMonitor
from platform_adapter.cross_robot.qualification import fingerprint,validate_certificate,validate_contract
from platform_adapter.cap.equipment import ROOT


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


class QualificationBindingTests(unittest.TestCase):
    def hardware(self,n=6):
        return {'robot_spec':{'robot_id':'previously_unseen_arm','usd_path':''},
            'ee_to_tcp':{'position_m':[0,0,.1],'quaternion_wxyz':[1,0,0,0]},
            'control_profile':{},'arm_joint_names':[f'axis_{i}' for i in range(n)],
            'gripper_joint_names':['finger'],'gripper_joint_units':['rad'],
            'gripper_drive':{'joint_stiffness':[100.],'joint_damping':[5.],'joint_effort_limits':[5.]},
            'sim_dt':1/60,'motion_policy':'continuous','motion_contract':MotionContract().to_dict(),
            'base_position_m':[0,0,0],'base_quaternion_wxyz':[1,0,0,0],
            'runtime_sources':{'platform_adapter/cross_robot/bridge.py':'measured_version'},
            'kinematics':{'arm_dof':n,'jacobian_shape':[6,n]}}

    def test_unseen_robot_identity_six_and_eight_axes_use_same_contract(self):
        for n in [6,7,8,12]:validate_contract(self.hardware(n))
        with self.assertRaises(ValueError):validate_contract(self.hardware(5))

    def test_changed_tool_drives_period_or_source_invalidates_certificate(self):
        from platform_adapter.ablation.io import sha256
        with tempfile.TemporaryDirectory(dir=ROOT/'platform_adapter/config') as t:
            p=Path(t);e=p/'probe.json';e.write_text('{"measured_probe": true}')
            h=self.hardware();digest,_=fingerprint(h)
            cert={'fingerprint':digest,'motion_passed':True,'gripper_passed':True,
                'evidence_files':{str(e.relative_to(ROOT)):sha256(e)}}
            f=p/'qualification.json';f.write_text(json.dumps(cert))
            validate_certificate(f,h)
            for key,value in [('sim_dt',.01),('control_profile',{'joint_position_gain_scale':2}),
                              ('ee_to_tcp',{'position_m':[0,0,.2]}),('runtime_sources',{'new':'version'})]:
                changed=dict(h);changed[key]=value
                with self.assertRaises(ValueError):validate_certificate(f,changed)
            e.write_text('{"changed": true}')
            with self.assertRaises(ValueError):validate_certificate(f,h)

    def test_motion_only_does_not_authorize_grasp(self):
        from platform_adapter.ablation.io import sha256
        with tempfile.TemporaryDirectory(dir=ROOT/'platform_adapter/config') as t:
            p=Path(t);e=p/'probe.json';e.write_text('{}');h=self.hardware()
            digest,_=fingerprint(h);f=p/'qualification.json'
            f.write_text(json.dumps({'fingerprint':digest,'motion_passed':True,'gripper_passed':False,
                'evidence_files':{str(e.relative_to(ROOT)):sha256(e)}}))
            validate_certificate(f,h,require_grasp=False)
            with self.assertRaises(ValueError):validate_certificate(f,h,require_grasp=True)


if __name__=='__main__':unittest.main()
