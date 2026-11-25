import json
import tempfile
import unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from platform_adapter.cross_robot.planning import SerialModel
from platform_adapter.cross_robot.diagnose import diagnose,compare
from platform_adapter.cross_robot.verification import verify_grasp
from platform_adapter.cap.equipment import PIPETTE


class SerialModelTests(unittest.TestCase):
    def model(self,n=2):
        p=np.array([2.,0,0]);axes=[np.array([0.,0,1]),np.array([0.,0,1])]
        pivots=[np.zeros(3),np.array([1.,0,0])]
        for i in range(n-2):
            axes.append(np.eye(3)[i%3]);pivots.append(p)
        j=np.column_stack([np.r_[np.cross(w,p-c),w] for w,c in zip(axes,pivots)])
        return SerialModel({'joint_positions_rad':[0.]*n,'soft_limits_rad':[[-2.,2.]]*n,
            'ee_position_world_m':p.tolist(),'ee_quaternion_wxyz':[1,0,0,0],
            'link_origin_jacobian':j.tolist()})

    def test_finite_rotation_matches_planar_closed_form_for_two_six_and_seven_joints(self):
        for n in [2,6,7]:
            m=self.model(n);q=np.zeros(n);q[:2]=[.7,-1.1];actual=m.forward(q)
            np.testing.assert_allclose(actual[:3,3],[np.cos(.7)+np.cos(-.4),np.sin(.7)+np.sin(-.4),0],atol=1e-12)
            np.testing.assert_allclose(actual[:3,:3],Rotation.from_rotvec([0,0,-.4]).as_matrix(),atol=1e-12)

    def test_bounded_ik_finds_reachable_pose_without_crossing_limits(self):
        m=self.model();p,q=m.pose([.6,-.8]);r=m.solve(p,q)
        self.assertTrue(r['feasible']);self.assertGreater(r['minimum_joint_margin_rad'],0)
        np.testing.assert_allclose(r['joint_positions_rad'],[.6,-.8],atol=.001)

    def test_failed_ik_is_not_relabelled_global_unreachable(self):
        r=self.model().solve([4,0,0],[1,0,0,0],starts=2)
        self.assertFalse(r['feasible']);self.assertGreater(r['position_error_m'],1)
        self.assertNotIn('globally_unreachable',r)


class MigrationDiagnosisTests(unittest.TestCase):
    def test_ejected_object_cannot_pass_from_height_alone(self):
        native={'success':True,'original_evaluator_success':True,'reason':'success'}
        result=verify_grasp(native,{'attempts':[{'verdict':'lost'}]})
        self.assertFalse(result['success']);self.assertTrue(result['original_evaluator_success'])
        self.assertTrue(native['success'])
        self.assertFalse(verify_grasp({'success':False,'reason':'tilt'}, {'attempts':[{'verdict':'held'}]})['success'])
        self.assertTrue(verify_grasp(native,{'attempts':[{'verdict':'held'}]})['success'])

    def write(self,p,name,value):
        f=p/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text(json.dumps(value))

    def test_calibration_native_false_is_not_a_grasp_failure(self):
        with tempfile.TemporaryDirectory() as t:
            p=Path(t);self.write(p,'source_manifest.json',{'episode_kind':'calibration'})
            self.write(p,'result.json',{'success':False,'reason':'tube_height_hold_not_reached'})
            r=diagnose(p)
            self.assertEqual(r['status'],'calibration_only');self.assertFalse(r['findings'])

    def test_full_rank_does_not_hide_joint_limit_failure(self):
        with tempfile.TemporaryDirectory() as t:
            p=Path(t);self.write(p,'source_manifest.json',{'episode_kind':'task'})
            self.write(p,'hardware.json',{'arm_joint_names':['a','b']})
            self.write(p,'last_motion_failure.json',{'endpoint_error_m':.024,
                'kinematics':{'lower_margin_rad':[1,1],'upper_margin_rad':[1,0],
                    'rank_at_1e_minus_4':6,'joint_positions_rad':[0,2],'joint_position_targets_rad':[0,2]}})
            r=diagnose(p);self.assertEqual(r['findings'][0]['code'],'joint_limit_constrained_motion')
            self.assertEqual(r['findings'][0]['evidence']['near_limit_joints_rad'],{'b':0})

    def test_tracking_lag_and_shared_symptoms_do_not_claim_identical_cause(self):
        with tempfile.TemporaryDirectory() as t:
            p=Path(t);self.write(p,'path_failure.json',{'error':'TCP path tracking error .04m',
                'samples':[{'position_error_m':.04,'kinematics':{'joint_positions_rad':[0],
                'joint_position_targets_rad':[.12],'rank_at_1e_minus_4':6}}]})
            r=diagnose(p);codes={f['code'] for f in r['findings']}
            self.assertIn('joint_tracking_lag',codes);self.assertIn('cartesian_tracking_failure',codes)
            c=compare(r,r);self.assertEqual(set(c['shared_symptom_codes']),codes)
            self.assertIn('do not prove identical root causes',c['interpretation'])

    def test_startup_failure_has_priority_over_calibration_kind(self):
        with tempfile.TemporaryDirectory() as t:
            p=Path(t);self.write(p,'source_manifest.json',{'episode_kind':'calibration'})
            self.write(p,'infrastructure_error.json',{'error':'startup timeout'})
            self.assertEqual(diagnose(p)['status'],'infrastructure_failed')

    @unittest.skipUnless((PIPETTE / 'Scripts/Robot/robot_registry.py').is_file(), 'Pipette registry is unavailable')
    def test_drive_tuning_is_bounded_and_not_a_task_waypoint(self):
        from dataclasses import asdict
        from platform_adapter.cap.equipment import ROOT,add_pipette
        add_pipette()
        from Robot.robot_registry import XARM7_SPEC,ROBOT_REGISTRY
        from platform_adapter.cross_robot.robots import register_descriptor
        data=asdict(XARM7_SPEC);data['robot_id']='test_drive_config'
        try:
            with tempfile.TemporaryDirectory(dir=ROOT/'platform_adapter/config') as t:
                path=Path(t)/'robot.json'
                for scale in [0,9,float('nan')]:
                    path.write_text(json.dumps({'robot_spec':data,'control_profile':{'joint_position_gain_scale':scale}}))
                    with self.assertRaises(ValueError):register_descriptor(data['robot_id'],path)
                path.write_text(json.dumps({'robot_spec':data,'control_profile':{'joint_position_gain_scale':5.,'joint_velocity_gain_scale':3.}}))
                profile=register_descriptor(data['robot_id'],path)
                self.assertEqual(profile['joint_position_gain_scale'],5.)
        finally:ROBOT_REGISTRY.pop(data['robot_id'],None)


if __name__=='__main__':unittest.main()
