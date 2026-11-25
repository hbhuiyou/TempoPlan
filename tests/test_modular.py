import inspect
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from platform_adapter.cap.equipment import ROOT
from platform_adapter.modular.skills import MotionSkills
from platform_adapter.modular.control import resolve,validate
from platform_adapter.modular.perception import point_from_pixel,point_from_region
from platform_adapter.modular.metrics import finite_metrics
from platform_adapter.modular.impedance import arm_damping_mode
from platform_adapter.modular.programs import program_steps
from platform_adapter.modular.trajectory import transit_profile


class FakeAPI:
    def __init__(self):
        self.position=np.array([.3,0,1.]);self.quat=[0,1,0,0];self.fingers=[.04,.04];self.commands=[]
    def call(self,op,**args):
        if op=='capabilities':return {'tool_point_local_m':[0,0,.1034]}
        if op=='state':return {'hand_position_world_m':self.position.tolist(),'hand_quat_wxyz':self.quat,
                               'finger_position_m':self.fingers}
        if op=='move_continuous':
            self.commands.append(('continuous',args['xyz_m'],args['measurement_id']))
            self.position+=args['xyz_m'];return {'endpoint_error_m':0.}
        raise AssertionError(op)
    def move_relative(self,v,mid,speed):
        self.commands.append(('move',v,mid));self.position+=v
    def rotate_tool(self,v,mid):self.commands.append(('rotate',v,mid))
    def open_gripper(self,mid):self.fingers=[.04,.04];self.commands.append(('open',mid));return {}
    def close_gripper(self,mid):self.fingers=[.01,.01];self.commands.append(('close',mid));return {}
    def hold(self,seconds,mid):self.commands.append(('hold',seconds,mid))


class ModularContracts(unittest.TestCase):
    def test_side_approach_normalizes_direction_and_rejects_zero(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            s=self.skills(folder)
            with self.assertRaises(ValueError):s.approach([.5,0,.95],direction_world=[0,0,0])
            self.assertEqual(s.api.commands,[])
            s.approach([.5,0,.95],direction_world=[-2,0,0],continuous=True)
            self.assertTrue(np.allclose(s.api.position,[.45,0,1.0534]))
            self.assertEqual(len(s.api.commands),1)

    def test_transit_has_bounded_speed_monotonic_position_and_stops(self):
        for distance in [.001,.05,.4,.8]:
            profile=transit_profile(distance,.25,1/60)
            positions=np.array([0]+[p[0]*distance for p in profile])
            self.assertTrue(np.all(np.diff(positions)>=0))
            self.assertLessEqual(float(np.diff(positions).max()),.25/60+1e-8)
            self.assertEqual(profile[-1],(1.,0.))
            self.assertLessEqual(max(p[1] for p in profile),.25)

    def test_continuous_move_keeps_sensor_target_and_bounds(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            s=self.skills(folder);s.move_to([.55,.1,1.05],continuous=True)
            self.assertTrue(np.allclose(s.api.position,[.55,.1,1.05]))
            self.assertEqual(len(s.api.commands),1)
            self.assertEqual(s.api.commands[0][0],'continuous')
            self.assertEqual(s.api.commands[0][-1],'actual_obs')
            with self.assertRaises(ValueError):s.move_continuous([.81,0,0])

    def test_transfer_uses_visual_destination_and_proprioceptive_height(self):
        steps=program_steps('pick_up_the_pipette','transfer',
            landmarks={'destination':{'point_world_m':[.4,.1,.5]}},
            robot={'hand_position_world_m':[.6,0,1.2]})
        self.assertTrue(np.allclose(steps[0]['args']['position_world_m'],[.34,.1,1.2]))

    def test_force_mode_restores_motor_gains_after_interruption(self):
        from types import SimpleNamespace
        class Gains(np.ndarray):
            def clone(self):return self.copy()
        original=np.array([[80.,80.,80.,80.,80.,80.,80.,1000.,1000.]]).view(Gains)
        robot=SimpleNamespace(data=SimpleNamespace(joint_damping=original.copy()))
        def write(value,joint_ids):robot.data.joint_damping[:,joint_ids]=value
        robot.write_joint_damping_to_sim=write
        with self.assertRaisesRegex(RuntimeError,'interrupted'):
            with arm_damping_mode(robot,list(range(7))):
                self.assertTrue(np.all(robot.data.joint_damping[:,:7]==5.))
                self.assertTrue(np.all(robot.data.joint_damping[:,7:]==1000.))
                raise RuntimeError('interrupted')
        self.assertTrue(np.array_equal(robot.data.joint_damping,original))

    def test_push_stops_remaining_segments_when_obstructed(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            s=self.skills(folder);calls=[]
            def blocked(op,**args):
                calls.append((op,args));return {'completed':False,'contact_confirmed':False}
            s.api.call=blocked
            result=s.push([.2,0,0])
            self.assertFalse(result['completed']);self.assertEqual(len(calls),1)
            self.assertLessEqual(np.linalg.norm(calls[0][1]['xyz_m']),.095)
            self.assertEqual(calls[0][1]['measurement_id'],'actual_obs')

    def test_unobserved_metrics_are_json_null_without_changing_success(self):
        result=finite_metrics({'success':False,'metrics':{'distance':float('inf'),'samples':[float('-inf'),.1]}})
        self.assertEqual(json.loads(json.dumps(result,allow_nan=False)),
                         {'success':False,'metrics':{'distance':None,'samples':[None,.1]}})

    def skills(self,folder):
        s=MotionSkills.__new__(MotionSkills);s.api=FakeAPI();s.run=Path(folder)
        s.tool_offset=np.array([0,0,.1034]);s.measurement_id='actual_obs';return s

    def test_shared_motion_bounds_and_frame(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            s=self.skills(folder);s.move_to([.55,.10,1.05]);s.rotate([0,-.5,0])
            self.assertTrue(np.allclose(s.api.position,[.55,.10,1.05]))
            self.assertTrue(all(np.linalg.norm(c[1])<=.10 for c in s.api.commands if c[0]=='move'))
            self.assertTrue(all(np.linalg.norm(c[1])<=.35 for c in s.api.commands if c[0]=='rotate'))
            self.assertTrue(all(c[-1]=='actual_obs' for c in s.api.commands))

    def test_grasp_composes_common_methods_and_does_not_assert_contact(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            s=self.skills(folder);result=s.grasp([.5,0,.95])
            self.assertFalse(result['contact_confirmed'])
            self.assertTrue(result['requires_visual_lift_check'])
            self.assertEqual(sum(c[0]=='close' for c in s.api.commands),1)
            self.assertTrue(np.allclose(s.api.position,[.5,0,1.0534]))

    def test_image_grounding_and_wrist_denial(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            path=Path(folder)/'depth.npy';np.save(path,np.full((10,10),2.,dtype=np.float32))
            o={'measurement_id':'image','cameras':{'top':{'depth_m':str(path),
                'K':[[10,0,5],[0,10,5],[0,0,1]],'position_world_m':[1,2,3],
                'quat_world_from_optical_wxyz':[1,0,0,0]}}}
            p=point_from_pixel(o,'top',[5,5]);self.assertEqual(p['point_world_m'],[1,2,5])
            with self.assertRaises(ValueError):point_from_pixel(o,'wrist',[5,5])
            with self.assertRaises(ValueError):point_from_pixel(o,'top',[-1,5])
            self.assertEqual(resolve({'anchor':'object','offset_m':[0,0,-.02]}, {'object':p}),[1,2,4.98])
            depth=np.full((10,10),2.,dtype=np.float32);depth[5,5]=2.5;np.save(path,depth)
            with self.assertRaisesRegex(ValueError,'spans'):point_from_pixel(o,'top',[5,5])
            p=point_from_pixel(o,'top',[5,5],radius=0,depth_pixel=[2,2])
            self.assertEqual(p['point_world_m'],[1,2,5])
            self.assertEqual(p['depth_pixel_xy'],[2,2])
            region=point_from_region(o,'top',[5,5],[1,1,9,9])
            self.assertEqual(region['point_world_m'],[1,2,5])
            self.assertGreater(region['valid_depth_samples'],6)

    def test_fresh_review_and_explicit_skill_whitelist(self):
        state={'measurement_id':'a','views':['top','main']}
        d={'measurement_id':'a','inspected_views':['top','main'],'visual_reason':'Observed target',
           'steps':[{'skill':'move','args':{'delta_m':[0,0,.01]}}]}
        validate(state,d);state['measurement_id']=None
        with self.assertRaises(ValueError):validate(state,d)
        state['measurement_id']='a';d['steps']=[{'skill':'set_object_pose'}]
        with self.assertRaises(ValueError):validate(state,d)

    def test_skill_implementation_has_no_task_dispatch_or_scene_names(self):
        source=inspect.getsource(__import__('platform_adapter.modular.skills',fromlist=['MotionSkills']))
        for forbidden in ['pick_up_the_tube','pick_up_the_pipette','centrifuge','/World/','get_pose','Usd']:
            self.assertNotIn(forbidden,source)


if __name__=='__main__':unittest.main()
