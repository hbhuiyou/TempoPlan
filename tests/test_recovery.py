import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from platform_adapter.recovery.bridge import RecoveryBridge
import numpy as np
from platform_adapter.cap.equipment import ROOT
from platform_adapter.recovery.control import execute, predict_target, validate_phase
from platform_adapter.ablation.io import sha256


class RecoveryContracts(unittest.TestCase):
    def setup_run(self,folder):
        run=Path(folder)
        (run/'source_manifest.json').write_text(json.dumps({'original_timeout_sim_s':12,'recovery_budget_sim_s':12}))
        (run/'planner_state.json').write_text(json.dumps({'measurement_id':'obs_0','views':['top','main'],
            'landmarks':{},'observation':{'robot':{'elapsed_sim_s':4},'measurement_id':'obs_0'}}))
        state={'phase':'pending_verification','attempts':[{'number':1,'grasp_args':{'point_world_m':[.5,0,1]}}],
               'events':[],'max_attempts':2}
        (run/'recovery_state.json').write_text(json.dumps(state));return run

    def assessment(self,verdict):
        return {'phase':'assess','measurement_id':'obs_0','inspected_views':['top','main'],
                'visual_reason':'Actual image evidence for the test','verdict':verdict}

    def test_empty_grasp_generates_retreat_and_open_without_finishing(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            run=self.setup_run(folder)
            with patch('platform_adapter.recovery.control.decide',return_value={}) as dispatch:
                p=execute(run,self.assessment('empty'))
            self.assertEqual(p['recovery']['phase'],'needs_relocalization')
            steps=dispatch.call_args.args[1]['steps']
            self.assertEqual([s['skill'] for s in steps],['move_continuous','gripper'])
            self.assertEqual(steps[1]['args'],{'closed':False})
            self.assertTrue(np.allclose(steps[0]['args']['delta_m'],[0,0,.06]))

    def test_second_empty_grasp_stops_instead_of_retrying_forever(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            run=self.setup_run(folder);s=json.loads((run/'recovery_state.json').read_text())
            s['attempts'].append(dict(s['attempts'][0],number=2));(run/'recovery_state.json').write_text(json.dumps(s))
            with patch('platform_adapter.recovery.control.decide',return_value={}):p=execute(run,self.assessment('empty'))
            self.assertEqual(p['recovery']['phase'],'stopped')
            self.assertEqual(p['recovery']['events'][-1]['stop_reason'],'attempt_limit')

    def test_uncertain_does_not_trigger_blind_grasp(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            run=self.setup_run(folder)
            with patch('platform_adapter.recovery.control.decide',return_value={}) as dispatch:p=execute(run,self.assessment('uncertain'))
            self.assertEqual(p['recovery']['phase'],'stopped')
            self.assertEqual(dispatch.call_args.args[1]['steps'],[{'skill':'hold','args':{'seconds':0}}])

    def test_unverified_grasp_cannot_continue_or_repeat(self):
        state={'phase':'pending_verification','attempts':[{}]}
        with self.assertRaises(ValueError):validate_phase(state,'continue',{'steps':[{'skill':'lift'}]})
        with self.assertRaises(ValueError):validate_phase(state,'attempt',{'steps':[{'skill':'grasp'}]})

    def test_execution_error_stops_recovery_without_erasing_it(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            run=self.setup_run(folder)
            with patch('platform_adapter.recovery.control.decide',return_value={'execution_error':'tracking limit'}):
                p=execute(run,self.assessment('empty'))
            self.assertEqual(p['recovery']['phase'],'stopped')
            self.assertEqual(p['recovery']['execution_error'],'tracking limit')

    def test_unchanged_retry_is_rejected_before_robot_dispatch(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            run=self.setup_run(folder);s=json.loads((run/'recovery_state.json').read_text());s['phase']='needs_relocalization'
            (run/'recovery_state.json').write_text(json.dumps(s))
            d={'phase':'attempt','measurement_id':'obs_0','inspected_views':['top','main'],'visual_reason':'fresh image',
               'change_reason':'claims change','steps':[{'skill':'grasp','args':{}}]}
            with patch('platform_adapter.recovery.control.predict_target',return_value={'point_world_m':[.5,0,1]}),patch('platform_adapter.recovery.control.decide') as dispatch:
                with self.assertRaisesRegex(ValueError,'correct target'):execute(run,d)
            dispatch.assert_not_called()

    def test_stale_anchor_cannot_start_retry(self):
        planner={'measurement_id':'fresh','landmarks':{'old':{'measurement_id':'old','point_world_m':[.5,0,1]}}}
        with self.assertRaisesRegex(ValueError,'Relocalize'):
            predict_target(planner,[{'skill':'grasp','args':{'point_world_m':{'anchor':'old'}}}])

    def test_recovery_budget_cannot_extend_platform_deadline(self):
        def initialize(bridge, args):
            bridge.timeout = 12.
        with patch('platform_adapter.modular.bridge.TaskBridge.__init__', initialize):
            self.assertEqual(RecoveryBridge(SimpleNamespace(budget=None)).timeout, 12)
            self.assertEqual(RecoveryBridge(SimpleNamespace(budget=12)).timeout, 12)
            with self.assertRaisesRegex(ValueError, 'platform original deadline'):
                RecoveryBridge(SimpleNamespace(budget=30))

    def test_archived_v2_executor_matches_its_published_manifest(self):
        archive = ROOT / 'archive/releases/modular_skills_v2'
        manifest = json.loads((archive / 'manifest.json').read_text())
        for name, digest in manifest['files'].items():
            self.assertEqual(sha256(archive / name), digest, name)


if __name__=='__main__':unittest.main()
