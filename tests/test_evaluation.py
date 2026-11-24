import unittest

from robot_base.evaluation import score_episode, wilson_interval


class EpisodeScoringTests(unittest.TestCase):
    def score(self, **override):
        data = dict(evaluator_passed=True, action_error=False, elapsed_sim_s=11.,
                    original_deadline_s=7.,
                    visual_verdict="goal_verified", required_verdict="goal_verified",
                    visual_evidence=["frame.png"], review_source="independent")
        return score_episode(**(data | override))

    def test_overtime_fails_in_development_and_test(self):
        record = self.score()
        self.assertFalse(record["success_within_original_deadline"])

    def test_invalid_original_deadline_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "original task deadline"):
            self.score(original_deadline_s=0.)

    def test_errors_or_missing_evidence_prevent_success(self):
        for changes in ({"action_error": True}, {"evaluator_passed": False},
                        {"visual_evidence": []}, {"visual_verdict": "pending"}):
            self.assertFalse(self.score(**changes)["complete"])

    def test_distinct_review_provenance_is_preserved(self):
        record = self.score(elapsed_sim_s=3., review_source="self_reviewed")
        self.assertTrue(record["success_within_original_deadline"])
        self.assertEqual(record["review_source"], "self_reviewed")

    def test_unrun_batch_has_no_interval(self):
        self.assertIsNone(wilson_interval(0, 0))
        low, high = wilson_interval(10, 10)
        self.assertAlmostEqual(low, .7225, places=3)
        self.assertAlmostEqual(high, 1.)
