import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
import numpy as np
from cap.equipment import ROOT
from staged.bridge import validate_views, StagedBridge, needs_micro_settle
from staged.control import validate_decision


class StagedContracts(unittest.TestCase):
    def test_precision_wait_is_for_open_gripper_lateral_micro_steps(self):
        self.assertTrue(needs_micro_settle([0,-.003,0],True))
        self.assertFalse(needs_micro_settle([0,0,.05],False))
        self.assertFalse(needs_micro_settle([0,0,-.02],True))
        self.assertFalse(needs_micro_settle([0,.003,0],False))

    def test_wrist_requires_handoff_and_cannot_expose_geometry(self):
        with self.assertRaisesRegex(ValueError,'handoff'):
            validate_views('fixed',['top','wrist'],False)
        for phase in ['fixed','fine']:
            with self.assertRaises(ValueError):
                validate_views(phase,['wrist'],True)
        validate_views('fine',['top','main','wrist'],False)

    def test_handoff_requires_completed_coarse_approach(self):
        state={'measurement_id':'a','views':['top','main'],'phase':'fixed','coarse_done':False}
        decision={'measurement_id':'a','inspected_views':['top'],'visual_reason':'Gripper is visible', 'action':'enable_wrist'}
        with self.assertRaisesRegex(ValueError,'coarse approach'):
            validate_decision(state,decision)
        state['coarse_done']=True
        validate_decision(state,decision)

    def test_each_correction_requires_a_fresh_reviewed_wrist_frame(self):
        state={'measurement_id':'a','views':['wrist','top'],'phase':'fine','coarse_done':True}
        decision={'measurement_id':'a','inspected_views':['top'],'visual_reason':'Tube offset',
                  'action':'move','xyz_m':[.003,0,0]}
        with self.assertRaisesRegex(ValueError,'wrist image'):
            validate_decision(state,decision)
        decision['inspected_views']=['wrist']
        validate_decision(state,decision)
        state['measurement_id']=None
        decision['measurement_id']=None
        with self.assertRaisesRegex(ValueError,'latest observation'):
            validate_decision(state,decision)

    def test_lateral_correction_cannot_be_a_large_open_loop_move(self):
        state={'measurement_id':'a','views':['wrist'],'phase':'fine','coarse_done':True}
        decision={'measurement_id':'a','inspected_views':['wrist'],'visual_reason':'Test',
                  'action':'move','xyz_m':[.02,0,0]}
        with self.assertRaisesRegex(ValueError,'6 mm'):
            validate_decision(state,decision)

    def test_wrist_is_optional_when_model_can_continue_from_fixed_views(self):
        state={'measurement_id':'a','views':['top','main'],'phase':'fixed','coarse_done':True}
        decision={'measurement_id':'a','inspected_views':['main'],'visual_reason':'Fixed view is sufficient',
                  'action':'move','xyz_m':[0,0,-.01]}
        validate_decision(state,decision)
        state['coarse_done']=False
        with self.assertRaisesRegex(ValueError,'completed coarse'):
            validate_decision(state,decision)

    def test_wrist_capture_does_not_read_pose_intrinsics_or_depth(self):
        class Array:
            def __init__(self,value): self.value=np.asarray(value)
            def __getitem__(self,key): return Array(self.value[key])
            def detach(self): return self
            def cpu(self): return self
            def numpy(self): return self.value
        class Forbidden:
            def __getitem__(self,key):
                raise AssertionError('Camera pose must not be queried')
        rgb=np.indices((640,640))[0]%256
        rgb=np.stack([rgb,rgb,rgb],axis=-1).astype(np.uint8)
        sensor=SimpleNamespace(update=lambda *a,**k:None,
                               data=SimpleNamespace(output={'rgb':Array(rgb[None])}))
        with tempfile.TemporaryDirectory(dir=ROOT/'results') as temporary:
            bridge=StagedBridge.__new__(StagedBridge)
            bridge.phase='fine';bridge.path=Path(temporary);bridge.dt=1/60;bridge.obs_ids=set()
            (bridge.path/'observations').mkdir()
            bridge.sim=SimpleNamespace(render=lambda:None)
            bridge.hand_view=SimpleNamespace(get_world_poses=lambda **k:(Array([[0,0,0]]),None))
            bridge.state=lambda:{'hand_position_world_m':[0,0,0]}
            bridge.cameras={'wrist':sensor};bridge.camera_views=Forbidden()
            observation=bridge.observe_selected(['wrist'])
            self.assertEqual(set(observation['cameras']['wrist']),{'rgb'})
            self.assertTrue(Path(observation['cameras']['wrist']['rgb']).exists())
            self.assertEqual(list(bridge.path.rglob('*_depth.npy')),[])


if __name__=='__main__':
    unittest.main()
