"""Study integrity: held-out scoring and seed reproducibility, no simulation."""
import unittest
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
from agent_benchmark import study
from agent_benchmark.study import TASKS, make_layouts, evaluate_result, require_development, wilson
from ablation.io import sha256


class StudyTests(unittest.TestCase):
    def test_prepare_without_author_results(self):
        registry = SimpleNamespace(
            get_task_preset=lambda task: SimpleNamespace(robot_id='franka_panda'),
            get_task_timeout_seconds=lambda preset: 12)
        with TemporaryDirectory() as directory:
            root = Path(directory)
            source = root/'controller.py'
            source.write_text('# frozen code\n')
            output = root/'independent_agent'
            with patch.multiple(study, ROOT=root, STUDY=output, QUALIFICATION=None), \
                 patch.object(study, 'add_pipette'), \
                 patch.object(study, 'make_layouts', return_value={'placements': []}), \
                 patch.object(study, 'frozen_files', return_value=[source]), \
                 patch.dict('sys.modules', {'Data.task_registry': registry}):
                summary = study.prepare()
                study.verify_freeze()
                self.assertEqual(study.prepare()['plan'], summary['plan'])
            self.assertFalse((root/'results').exists())
            self.assertEqual(summary['completed'], 0)
            self.assertEqual(len(summary['tasks']), 9)
            protocol = json.loads((output/'protocol.json').read_text())
            self.assertFalse(protocol['historical_results_visible'])
            self.assertIsNone(protocol['motion_qualification'])
            self.assertNotIn('planned_total', protocol)
            self.assertEqual(protocol['development']['layout_per_task'], 'dev_0')
            self.assertNotIn('first_source_summary_sha256', protocol)
            self.assertNotIn('recent_ledger_sha256', protocol)
            for spec in protocol['task_catalog']:
                self.assertNotIn('successful_development_evidence', spec)

    def layouts(self, **kwargs):
        registry = SimpleNamespace(get_task_preset=lambda task: SimpleNamespace(
            robot_id='franka_panda', domain_randomization=SimpleNamespace(translation_groups=[])))
        sampling = SimpleNamespace(
            sample_group_offsets=lambda config, rng: {'g': [float(rng.random()), 0.0, 0.0]})
        with patch.object(study, 'add_pipette'), patch.dict('sys.modules', {
                'Data': SimpleNamespace(), 'Data.task_registry': registry,
                'Data.DomainRandomization': SimpleNamespace(),
                'Data.DomainRandomization.sampling': sampling}):
            return make_layouts(**kwargs)

    def test_seed0_covers_all_900(self):
        a = self.layouts(); b = self.layouts()
        self.assertEqual(a, b)
        tests = [r for r in a['placements'] if r['split'] == 'test']
        devs = [r for r in a['placements'] if r['split'] == 'dev']
        self.assertEqual(len(tests), 900)
        self.assertEqual(len(devs), len(TASKS))
        for task, _, _ in TASKS:
            rows = [r for r in tests if r['task'] == task]
            self.assertEqual(len(rows), 100)
            self.assertEqual(len({str(r['group_offsets']) for r in rows}), 100)
            self.assertEqual([r['id'] for r in devs if r['task'] == task], ['dev_0'])
        self.assertNotEqual(tests, [r for r in self.layouts(seed=1)['placements'] if r['split'] == 'test'])

    def test_development_layouts_do_not_move_test_layouts(self):
        a = self.layouts(); b = self.layouts(dev_seed=7)
        test_rows = lambda data: [r for r in data['placements'] if r['split'] == 'test']
        dev_rows = lambda data: [r['group_offsets'] for r in data['placements'] if r['split'] == 'dev']
        self.assertEqual(test_rows(a), test_rows(b))
        self.assertNotEqual(dev_rows(a), dev_rows(b))

    def test_development_success_unlocks_only_its_own_task(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'freeze.json').write_text('{}')
            success = {'study_freeze_sha256': sha256(root / 'freeze.json')}
            ledger = {'tasks': {task: {'development': {'success': None}} for task, _, _ in TASKS}}
            with patch.object(study, 'STUDY', root):
                with self.assertRaisesRegex(ValueError, 'no development success'):
                    require_development('pick_up_the_tube', ledger)
                ledger['tasks']['pick_up_the_tube']['development']['success'] = success
                self.assertEqual(require_development('pick_up_the_tube', ledger), success)
                with self.assertRaisesRegex(ValueError, 'no development success'):
                    require_development('close_the_centrifuge_lid', ledger)

    def test_development_success_must_match_the_current_freeze(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'freeze.json').write_text('{}')
            ledger = {'tasks': {'pick_up_the_tube': {'development': {
                'success': {'study_freeze_sha256': '0' * 64}}}}}
            with patch.object(study, 'STUDY', root):
                with self.assertRaisesRegex(ValueError, 'different freeze'):
                    require_development('pick_up_the_tube', ledger)

    def test_no_success_from_visual_alone(self):
        review = {'verdict': 'task_complete', 'image_evidence': {'main': 'proof'}}
        result = evaluate_result({'success': False, 'elapsed_sim_s': 3}, review, 'pick_up_the_tube', 7)
        self.assertFalse(result['success'])

    def test_no_success_from_native_alone(self):
        result = evaluate_result({'success': True, 'elapsed_sim_s': 3}, {}, 'pick_up_the_tube', 7)
        self.assertFalse(result['success'])

    def test_errors_cannot_be_erased_by_held_review(self):
        review = {'verdict': 'task_complete', 'image_evidence': {'main': 'proof'}}
        result = evaluate_result({'success': True, 'action_error': True, 'elapsed_sim_s': 3}, review, 'pick_up_the_tube', 7)
        self.assertFalse(result['success'])

    def test_extended_budget_is_not_original_deadline_success(self):
        review = {'verdict': 'released_and_stable', 'image_evidence': {'main': 'proof'}}
        result = evaluate_result({'success': True, 'elapsed_sim_s': 19.85}, review, 'place_the_petri_dish', 10)
        self.assertFalse(result['success'])
        self.assertFalse(result['original_deadline_met'])

    def test_held_object_not_placement(self):
        review = {'verdict': 'task_complete', 'image_evidence': {'main': 'proof'}}
        result = evaluate_result({'success': True, 'elapsed_sim_s': 8}, review, 'place_the_petri_dish', 10)
        self.assertFalse(result['success'])

    def test_positive_task_and_placement(self):
        for task, verdict in [('pick_up_the_tube', 'task_complete'), ('place_the_petri_dish', 'released_and_stable')]:
            result = evaluate_result({'success': True, 'elapsed_sim_s': 6},
                {'verdict': verdict, 'image_evidence': {'main': 'proof'}}, task, 10)
            self.assertTrue(result['success'])

    def test_unrun_has_no_success_rate(self):
        self.assertIsNone(wilson(0, 0))
        low, high = wilson(100, 100)
        self.assertLess(low, .97)
        self.assertAlmostEqual(high, 1)


if __name__ == '__main__':
    unittest.main()
