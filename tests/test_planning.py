import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from robot_base.planning import SerialModel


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
