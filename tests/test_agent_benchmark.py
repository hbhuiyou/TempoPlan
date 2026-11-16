"""Study integrity: held-out scoring and seed reproducibility, no simulation."""
import unittest
from agent_benchmark.study import TASKS, make_layouts, evaluate_result, wilson


class StudyTests(unittest.TestCase):
    def test_seed0_covers_all_900(self):
        a = make_layouts(); b = make_layouts()
        self.assertEqual(a, b)
        self.assertEqual(len(a['placements']), 900)
        for task, _, _ in TASKS:
            rows = [r for r in a['placements'] if r['task'] == task]
            self.assertEqual(len(rows), 100)
            self.assertEqual(len({str(r['group_offsets']) for r in rows}), 100)
        self.assertNotEqual(a['placements'], make_layouts(seed=1)['placements'])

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
