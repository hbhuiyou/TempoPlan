import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from generalization import timing


class GeneralizationAccounting(unittest.TestCase):
    def test_user_skip_retains_spent_time_without_fabricating_completion_or_resuming(self):
        with tempfile.TemporaryDirectory() as tmp,patch.object(timing,'STUDY',Path(tmp)):
            task='microscope_observation'
            timing.initialize();timing.transition(task,'analysis_and_coding')
            timing.skip_task(task,'Explicit user instruction')
            row=next(r for r in timing.report() if r['task']==task)
            self.assertEqual(row['status'],'skipped_by_user')
            self.assertIsNone(row['total_to_completion_wall_s'])
            self.assertIsNone(row['time_to_first_success_wall_s'])
            self.assertEqual(row['elapsed_since_start_wall_s'],
                next(r for r in timing.report() if r['task']==task)['elapsed_since_start_wall_s'])
            with self.assertRaisesRegex(ValueError,'skipped'):timing.transition(task,'startup')

    def test_axis_alignment_rotates_measured_direction_onto_support_direction(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from generalization.alignment import rotation_between
        cases=[([1,0,0],[0,1,0]),([0,0,-1],[-1,0,-1]),([0,1,0],[0,-1,0]),([1,2,3],[1,2,3])]
        for a,b in cases:
            av=np.asarray(a,float);bv=np.asarray(b,float)
            rotated=Rotation.from_rotvec(rotation_between(a,b)).apply(av/np.linalg.norm(av))
            np.testing.assert_allclose(rotated,bv/np.linalg.norm(bv),atol=1e-8)

    def test_zero_length_sensor_axis_is_rejected_before_generating_rotation(self):
        from generalization.alignment import rotation_between
        with self.assertRaisesRegex(ValueError,'zero'):rotation_between([0,0,0],[1,0,0])

    def test_excluded_tasks_cannot_accidentally_enter_the_timing_scope(self):
        with tempfile.TemporaryDirectory() as tmp,patch.object(timing,'STUDY',Path(tmp)):
            timing.initialize()
            d=json.loads((Path(tmp)/'timing.json').read_text())
            self.assertEqual(len(d['tasks']),12)
            self.assertFalse(set(d['tasks']) & timing.EXCLUDED)
            for task in timing.EXCLUDED:
                with self.assertRaises(ValueError):timing.transition(task,'analysis_and_coding')

    def test_clock_uses_monotonic_time_only_on_the_same_boot(self):
        a={'boot_id':'a','monotonic_ns':100,'wall_ns':200}
        b={'boot_id':'a','monotonic_ns':400,'wall_ns':900}
        self.assertAlmostEqual(timing.seconds(a,b),300e-9)
        b['boot_id']='b'
        self.assertAlmostEqual(timing.seconds(a,b),700e-9)

    def test_empty_or_partial_work_cannot_be_called_complete(self):
        with tempfile.TemporaryDirectory() as tmp,patch.object(timing,'STUDY',Path(tmp)):
            timing.initialize();timing.transition('take_the_centrifuge_tube_from_the_balance','analysis_and_coding')
            with self.assertRaisesRegex(ValueError,'three distinct'):
                timing.finish_task('take_the_centrifuge_tube_from_the_balance')
            rows=timing.report();row=next(r for r in rows if r['task']=='take_the_centrifuge_tube_from_the_balance')
            self.assertIsNone(row['total_to_completion_wall_s'])
            self.assertIsNone(row['time_to_first_success_wall_s'])


if __name__=='__main__':unittest.main()
