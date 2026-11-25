import unittest
import tempfile
import json
from pathlib import Path
import numpy as np
from platform_adapter.cross_robot.geometry import tcp_from_ee, ee_from_tcp, gripper_state, rotation
from platform_adapter.cross_robot.recipes import grasp_orientation
from platform_adapter.cross_robot.kinematics import analyze_jacobian, limit_avoidance_velocity, jacobian_at_point
from platform_adapter.cross_robot.calibrate import closing_axis
from platform_adapter.cap.equipment import PIPETTE


class CrossRobotGeometryTests(unittest.TestCase):
    def test_closing_axis_uses_mesh_motion_despite_asymmetric_pad_offsets(self):
        opened=[{'ee_local_tip_median_m':[.009,.06,.18]}, {'ee_local_tip_median_m':[-.009,-.06,.18]}]
        closed=[{'ee_local_tip_median_m':[.009,.01,.19]}, {'ee_local_tip_median_m':[-.009,-.01,.19]}]
        np.testing.assert_allclose(closing_axis(opened,closed,[0,0,1]),[0,1,0],atol=1e-12)

    def test_task_orientation_has_same_world_closing_and_approach_axes(self):
        r = rotation(grasp_orientation())
        np.testing.assert_allclose(r[:, 0], [0, -1, 0], atol=1e-12)
        np.testing.assert_allclose(r[:, 2], [np.sin(.65), 0, -np.cos(.65)], atol=1e-12)

    def test_tool_orientation_and_translation_round_trip(self):
        tool = {'position_m': [.02, -.01, .13],
                'quaternion_wxyz': [2**-.5, 0, 0, 2**-.5]}
        p, q = tcp_from_ee([.4, .2, .8], [0, 1, 0, 0], tool)
        np.testing.assert_allclose(p, [.42, .21, .67])
        ep, eq = ee_from_tcp(p, q, tool)
        np.testing.assert_allclose(ep, [.4, .2, .8])
        np.testing.assert_allclose(rotation(eq), np.diag([1, -1, -1]), atol=1e-12)

    def test_rotate_tcp_requires_translating_ee(self):
        tool = {'position_m': [0, 0, .1], 'quaternion_wxyz': [1, 0, 0, 0]}
        p, q = ee_from_tcp([.5, 0, 1], [2**-.5, 0, 2**-.5, 0], tool)
        np.testing.assert_allclose(p, [.4, 0, 1], atol=1e-12)
        actual, _ = tcp_from_ee(p, q, tool)
        np.testing.assert_allclose(actual, [.5, 0, 1], atol=1e-12)

    def test_signed_nero_fingers_are_both_open(self):
        state = gripper_state([.05, -.05], [.05, -.05], [0, 0], 'm')
        self.assertTrue(state['is_open'])
        self.assertIsNone(state['aperture_m'])
        self.assertFalse(gripper_state([.05, 0], [.05, -.05], [0, 0], 'm')['is_open'])

    def test_xarm_rotation_does_not_become_metric_aperture(self):
        self.assertTrue(gripper_state([0], [0], [.85], 'rad')['is_open'])
        state = gripper_state([.85], [0], [.85], 'rad')
        self.assertTrue(state['is_closed_empty_reference'])
        self.assertIsNone(state['aperture_m'])
        self.assertFalse(state['holding_confirmed'])


class VariableDofKinematicsTests(unittest.TestCase):
    def test_com_jacobian_shift_matches_rotating_link_velocity_for_six_and_seven_axes(self):
        for n in [6,7]:
            j=np.zeros((6,n));j[5,0]=1.
            shifted=jacobian_at_point(j,[.1,0,0])
            np.testing.assert_allclose(shifted[:3,0],[0,.1,0],atol=1e-12)
            np.testing.assert_allclose(shifted[3:],j[3:])

    def test_six_axis_full_rank_has_no_spare_posture_motion(self):
        j=np.diag([1.,.8,.7,.6,.5,.4]);q=np.array([0,0,0,0,0,.99])
        limits=np.tile([-1.,1.],(6,1))
        np.testing.assert_allclose(limit_avoidance_velocity(j,q,limits),np.zeros(6),atol=1e-12)
        self.assertEqual(analyze_jacobian(j,q,limits)['instantaneous_nullity'],0)

    def test_seven_axis_bias_preserves_task_twist(self):
        j=np.concatenate([np.eye(6),np.ones((6,1))*.2],axis=1)
        q=np.zeros(7);q[-1]=.99;limits=np.tile([-1.,1.],(7,1))
        v=limit_avoidance_velocity(j,q,limits)
        self.assertLess(v[-1],0)
        np.testing.assert_allclose(j@v,np.zeros(6),atol=1e-12)

    def test_six_axis_singular_configuration_loses_pose_rank(self):
        j=np.diag([1.,1.,1.,1.,1.,0.])
        d=analyze_jacobian(j,np.zeros(6),np.tile([-1.,1.],(6,1)))
        self.assertEqual(d['rank_at_1e_minus_4'],5)
        self.assertEqual(d['arm_dof'],6)

    def test_five_axis_is_not_reported_as_six_pose_constraints(self):
        d=analyze_jacobian(np.eye(6,5),np.zeros(5),np.tile([-1.,1.],(5,1)))
        self.assertEqual(d['rank_at_1e_minus_4'],5)
        self.assertEqual(d['jacobian_shape'],[6,5])


@unittest.skipUnless((PIPETTE / 'Scripts/Robot/robot_registry.py').is_file(), 'Pipette registry is unavailable')
class RobotDescriptorTests(unittest.TestCase):
    def test_new_six_axis_descriptor_needs_no_task_or_controller_branch(self):
        from dataclasses import asdict
        from platform_adapter.cap.equipment import add_pipette,ROOT
        add_pipette()
        from Robot.robot_registry import UR5E_SPEC,ROBOT_REGISTRY
        from platform_adapter.cross_robot.robots import register_descriptor
        data=asdict(UR5E_SPEC);data['robot_id']='test_six_axis';data['default_prim_path']='/World/test_six_axis'
        try:
            with tempfile.TemporaryDirectory(dir=ROOT/'platform_adapter/config') as temporary:
                p=Path(temporary)/'robot.json';p.write_text(json.dumps({'robot_spec':data}))
                profile=register_descriptor('test_six_axis',p)
                self.assertEqual(ROBOT_REGISTRY['test_six_axis'].ee_body_pattern,'wrist_3_link')
                self.assertEqual(profile['gravity_feedforward_limit_nm'],20.)
        finally:ROBOT_REGISTRY.pop('test_six_axis',None)

    def test_task_specific_tuning_cannot_be_hidden_in_control_profile(self):
        from dataclasses import asdict
        from platform_adapter.cap.equipment import add_pipette,ROOT
        add_pipette()
        from Robot.robot_registry import UR5E_SPEC
        from platform_adapter.cross_robot.robots import register_descriptor
        data=asdict(UR5E_SPEC);data['robot_id']='invalid_six_axis'
        with tempfile.TemporaryDirectory(dir=ROOT/'platform_adapter/config') as temporary:
            p=Path(temporary)/'robot.json'
            p.write_text(json.dumps({'robot_spec':data,'control_profile':{'task_grasp_depth_m':.02}}))
            with self.assertRaises(ValueError):register_descriptor('invalid_six_axis',p)


if __name__ == '__main__': unittest.main()
