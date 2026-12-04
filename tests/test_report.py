"""The per-task Markdown ledger renders the documented sections from one experiment."""
import unittest

from robot_base.report import render_task_report

SUMMARY = {
    "planned_tests": 2, "scored_tests": 2, "successes": 1,
    "development_rounds": 1, "development_wall_s": 123., "first_success_wall_s": 123.,
    "first_success": "episodes/development/dev/attempt_000",
    "infrastructure_failures": 0,
    "test_sim_s": 12.5, "test_sim_measured_attempts": 2, "test_wall_s": 30.,
    "calibration_wall_s": 5., "confidence_interval_95": [0.1, 0.9],
}
DEFINITION = {"development_started_epoch": 1_700_000_000., "spec": {"test_layouts": ["t0", "t1"]}}
EPISODES = [
    {"run": "episodes/development/dev/attempt_000", "phase": "development", "layout_id": "dev",
     "status": "completed", "evaluation_started": True, "started_epoch": 1_700_000_100.,
     "evaluation_started_epoch": 1_700_000_100., "finished_epoch": 1_700_000_160.,
     "score": {"success_within_original_deadline": True}},
    {"run": "episodes/test/t0/attempt_000", "phase": "test", "layout_id": "t0",
     "status": "completed", "evaluation_started": True, "started_epoch": 1_700_000_200.,
     "evaluation_started_epoch": 1_700_000_200., "finished_epoch": 1_700_000_210.,
     "score": {"success_within_original_deadline": True}},
    {"run": "episodes/test/t1/attempt_000", "phase": "test", "layout_id": "t1",
     "status": "completed", "evaluation_started": True, "started_epoch": 1_700_000_300.,
     "evaluation_started_epoch": 1_700_000_300., "finished_epoch": 1_700_000_305.,
     "failure_category": "time_limit", "reason": "Original task deadline exceeded",
     "score": {"success_within_original_deadline": False}},
]


def render(**kwargs):
    return render_task_report(task_id="pick_up_the_tube", label="Pick up the tube", summary=SUMMARY,
                              episodes=EPISODES, definition=DEFINITION, **kwargs)


class TaskReportTests(unittest.TestCase):
    def test_title_and_conclusion_follow_the_task_ledger(self):
        text = render()
        self.assertTrue(text.startswith("# Pick up the tube (`pick_up_the_tube`) — Task report"))
        self.assertIn("Completed 2/2 formal episodes. Success rate under the original evaluation is **1/2 = 50.00%** (1 failed)", text)

    def test_metrics_table_reports_timing_and_counts(self):
        text = render()
        self.assertIn("| Development episodes / wall time | 1 / 2 min 03 s |", text)
        self.assertIn("| Test result | 1/2 successful, 2 planned |", text)
        self.assertIn("| Simulation time | 12.50 s (2 measured episodes) |", text)
        self.assertIn("| Wilson 95% interval | 10.00%–90.00% |", text)
        self.assertIn("| Startup failures / interruptions after evaluation started | 0 / 0. Unscored. Retry within the declared limit. |", text)
        self.assertIn("`freeze.json`", text)

    def test_failure_table_uses_the_stable_category_code(self):
        text = render()
        self.assertIn("## Test failures by reason", text)
        self.assertIn("| Task deadline exceeded | 1 | `time_limit` |", text)
        self.assertIn("## Development failures by reason", text)
        self.assertIn("None.", text)

    def test_empty_batch_shows_untested_timing(self):
        summary = {**SUMMARY, "scored_tests": 0, "successes": 0, "test_sim_s": None,
                   "test_wall_s": 0., "confidence_interval_95": None}
        text = render_task_report(task_id="pick_up_the_tube", label="Pick up the tube",
                                  summary=summary, episodes=[], definition=DEFINITION)
        self.assertIn("| Simulation time | Not measured |", text)
        self.assertIn("| End-to-end test wall time | Not measured |", text)

    def test_report_counts_evidence_archive_failures(self):
        archive_failure = {"phase": "test", "status": "infrastructure_error",
                           "evaluation_started": True, "failure_category": "evidence_archive"}
        text = render_task_report(task_id="pick_up_the_tube", label="Pick up the tube",
                                  summary=SUMMARY, episodes=[*EPISODES, archive_failure])
        self.assertIn("evidence archive failures: 1", text)
        self.assertIn("1/2 successful", text)

    def test_extra_sections_and_labels_are_inserted(self):
        text = render(sections=[("Controller errors by episode", "Example details.")],
                      reason_labels={"Original task deadline exceeded": "Exceeded original task deadline"})
        self.assertIn("## Controller errors by episode\n\nExample details.", text)
        self.assertIn("| Exceeded original task deadline | 1 | `time_limit` |", text)


if __name__ == "__main__":
    unittest.main()
