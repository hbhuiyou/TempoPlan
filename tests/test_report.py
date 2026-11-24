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
    return render_task_report(task_id="pick_up_the_tube", label="抓取试管", summary=SUMMARY,
                              episodes=EPISODES, definition=DEFINITION, **kwargs)


class TaskReportTests(unittest.TestCase):
    def test_title_and_conclusion_follow_the_task_ledger(self):
        text = render()
        self.assertTrue(text.startswith("# 抓取试管（`pick_up_the_tube`）— 任务台账"))
        self.assertIn("完整2轮。成功率按原始评估汇总为 **1/2 = 50.00%（失败 1 轮）**", text)

    def test_metrics_table_reports_timing_and_counts(self):
        text = render()
        self.assertIn("| 开发回合 / 开发用时 | 1 回合 / 2分03秒 |", text)
        self.assertIn("| 测试结果 | 1/2 成功 / 已评估；计划2轮 |", text)
        self.assertIn("| 仿真物理时间 | 12.50 秒（2 轮实测） |", text)
        self.assertIn("| Wilson 95% 区间 | 10.00%–90.00% |", text)
        self.assertIn("| 启动失败 / 评价后中断 | 0 次 / 0 次；均不计分，需按声明上限重跑 |", text)
        self.assertIn("`freeze.json`", text)

    def test_failure_table_uses_the_stable_category_code(self):
        text = render()
        self.assertIn("## 测试失败原因与数量", text)
        self.assertIn("| 达到任务时限仍未完成 | 1 | `time_limit` |", text)
        self.assertIn("## 开发阶段失败原因与数量", text)
        self.assertIn("无。", text)

    def test_empty_batch_shows_untested_timing(self):
        summary = {**SUMMARY, "scored_tests": 0, "successes": 0, "test_sim_s": None,
                   "test_wall_s": 0., "confidence_interval_95": None}
        text = render_task_report(task_id="pick_up_the_tube", label="抓取试管",
                                  summary=summary, episodes=[], definition=DEFINITION)
        self.assertIn("| 仿真物理时间 | 未测 |", text)
        self.assertIn("| 测试端到端墙钟 | 未测 |", text)

    def test_report_counts_evidence_archive_failures(self):
        archive_failure = {"phase": "test", "status": "infrastructure_error",
                           "evaluation_started": True, "failure_category": "evidence_archive"}
        text = render_task_report(task_id="pick_up_the_tube", label="抓取试管",
                                  summary=SUMMARY, episodes=[*EPISODES, archive_failure])
        self.assertIn("证据归档失败 1 次", text)
        self.assertIn("1/2 成功 / 已评估", text)

    def test_extra_sections_and_labels_are_inserted(self):
        text = render(sections=[("控制器错误的逐轮细节", "示例说明。")],
                      reason_labels={"Original task deadline exceeded": "超过原任务时限"})
        self.assertIn("## 控制器错误的逐轮细节\n\n示例说明。", text)
        self.assertIn("| 超过原任务时限 | 1 | `time_limit` |", text)


if __name__ == "__main__":
    unittest.main()
