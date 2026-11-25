"""Per-task Markdown ledger rendered from one experiment directory."""
import json
from datetime import datetime, timezone
from pathlib import Path

from . import records

DEFAULT_EVIDENCE = ("experiment.json", "freeze.json", "summary.json", "episodes/")
DEFAULT_CATEGORY_LABELS = {
    "time_limit": "达到任务时限仍未完成",
    "endpoint_retry_required": "TCP 终点修正未完成",
    "tracking_retry_required": "TCP 轨迹跟踪恢复未完成",
    "tcp_retry_required": "TCP 动作恢复未完成",
    "task_evaluator": "原生任务判据未通过",
    "visual_review": "终态视觉审核未通过",
    "execution_error": "动作执行错误",
    "infrastructure_before_start": "评价前基础设施失败",
    "infrastructure_after_start": "评价后基础设施中断",
    "evidence_archive": "证据归档失败",
    "interrupted": "评价后中断",
    "unclassified": "未分类失败",
}


def _duration(seconds):
    if seconds is None:
        return "未测"
    total = int(round(seconds))
    hours, remainder = divmod(total, 3600)
    minutes, seconds = divmod(remainder, 60)
    if hours:
        return f"{hours}小时{minutes}分{seconds:02d}秒"
    if minutes:
        return f"{minutes}分{seconds:02d}秒"
    return f"{seconds}秒"


def _moment(epoch, tz):
    moment = datetime.fromtimestamp(epoch, tz=timezone.utc)
    if tz is None:
        return f"{moment:%Y-%m-%d %H:%M:%S} UTC"
    local = moment.astimezone(tz)
    return f"{local:%Y-%m-%d %H:%M:%S} {local.tzname() or 'local'}".rstrip()


def _moment_pair(epoch, tz):
    moment = datetime.fromtimestamp(epoch, tz=timezone.utc)
    if tz is None:
        return f"{moment:%Y-%m-%d %H:%M:%S} UTC"
    return f"{_moment(epoch, tz)}；UTC {moment.isoformat()}"


def _failure_rows(episodes, reason_labels, category_labels):
    grouped = {}
    for row in episodes:
        category = row.get("failure_category") or "unclassified"
        reason = row.get("reason") or ""
        grouped[(category, reason)] = grouped.get((category, reason), 0) + 1
    rows = []
    for (category, reason), count in sorted(grouped.items(), key=lambda item: (-item[1], item[0])):
        label = (reason_labels or {}).get(reason) or category_labels.get(category) or reason or category
        rows.append(f"| {label} | {count} | `{category}` |")
    return rows


def _failure_table(rows):
    if not rows:
        return ["无。"]
    return ["| 失败原因 | 数量 | 记录代码 |", "|---|---:|---|", *rows]


def render_task_report(*, task_id, label, summary, episodes, definition=None,
                       evidence=(), sections=(), reason_labels=None,
                       category_labels=None, tz=None, title=None):
    """Render one task ledger in the canonical per-task Markdown format."""
    category_labels = {**DEFAULT_CATEGORY_LABELS, **(category_labels or {})}
    definition = definition or {}
    planned = summary.get("planned_tests") or len(definition.get("spec", {}).get("test_layouts", ()))
    scored = summary.get("scored_tests", 0)
    successes = summary.get("successes", 0)
    failures = max(0, scored - successes)
    rate = successes / scored if scored else None
    start_epoch = definition.get("development_started_epoch")
    first_run = summary.get("first_success")
    first_success = next((row for row in episodes if row.get("run") == first_run), None)
    tests = [row for row in episodes if row.get("phase") == "test"]
    developments = [row for row in episodes if row.get("phase") == "development"]
    counted = [row for row in tests if records.is_scored(row)]
    interrupted = [row for row in tests if row.get("failure_category") == "interrupted"]
    timed = [row for row in counted if row.get("evaluation_started_epoch") is not None
             and "finished_epoch" in row]
    effective = sum(max(0., row["finished_epoch"] - row["evaluation_started_epoch"]) for row in timed)
    first_test_start = min((row["started_epoch"] for row in tests if "started_epoch" in row), default=None)
    evidence = tuple(evidence) or DEFAULT_EVIDENCE

    complete = (f"完整{planned}轮。" if planned and scored == planned
                else f"已完成 {scored}/{planned} 轮。" if planned else f"已完成 {scored} 轮。")
    rate_text = (f"**{successes}/{scored} = {rate:.2%}（失败 {failures} 轮）**" if scored else "**未测**")
    retry_row = f"| 启动失败 / 评价后中断 | {sum(row.get('failure_category') == 'infrastructure_before_start' for row in tests)} 次 / {len(interrupted)} 次"
    after_start = sum(row.get("failure_category") == "infrastructure_after_start" for row in tests)
    if after_start:
        retry_row += f"（另评价后基础设施失败 {after_start} 次）"
    archive_failures = sum(row.get("failure_category") == "evidence_archive" for row in tests)
    if archive_failures:
        retry_row += f"（另证据归档失败 {archive_failures} 次）"
    retry_row += "；均不计分，需按声明上限重跑 |"
    sim = summary.get("test_sim_s")
    sim_text = (f"{sim:.2f} 秒（{summary.get('test_sim_measured_attempts', 0)} 轮实测）"
                if scored and isinstance(sim, (int, float)) else "未测")
    wall_text = (_duration(summary.get("test_wall_s"))
                 if scored and isinstance(summary.get("test_wall_s"), (int, float)) else "未测")
    calibration_text = (_duration(summary.get("calibration_wall_s"))
                        if isinstance(summary.get("calibration_wall_s"), (int, float)) else "未测")
    interval = summary.get("confidence_interval_95")
    interval_text = (f"{interval[0]:.2%}–{interval[1]:.2%}"
                     if isinstance(interval, (list, tuple)) and len(interval) == 2 else "未测")
    lines = [f"# {title or label + '（`' + task_id + '`）— 任务台账'}", "", "## 结论", "",
             f"{complete}成功率按原始评估汇总为 {rate_text}。"
             f"开发记录为 **{summary.get('development_rounds', 0)} 回合、{_duration(summary.get('development_wall_s'))}**；"
             "开发失败原因、测试失败原因、启动失败和中断均合并在本任务这一份记录中；"
             "启动失败和评价后中断不计分，需按声明上限重跑。", "", "## 指标", "",
             "| 项目 | 记录 |", "|---|---|",
             f"| 开发回合 / 开发用时 | {summary.get('development_rounds', 0)} 回合 / {_duration(summary.get('development_wall_s'))} |",
             f"| 开发开始 | {_moment_pair(start_epoch, tz) if start_epoch else '未测'} |",
             f"| 首次成功 | {_moment_pair(first_success['finished_epoch'], tz) if first_success else '未测'}；"
             f"开发至首次成功 {_duration(summary.get('first_success_wall_s'))} |",
             f"| 测试批次首轮开始 | {_moment(first_test_start, tz) if first_test_start else '未测'} |",
             f"| 测试结果 | {successes}/{scored} 成功 / 已评估；计划{planned}轮 |",
             f"| 仿真物理时间 | {sim_text} |",
             f"| 测试端到端墙钟 | {wall_text} |",
             f"| 标定用时 | {calibration_text} |",
             f"| Wilson 95% 区间 | {interval_text} |",
             f"| Agent有效执行耗时 | {_duration(effective) if timed else '未测'}（逐轮 `evaluation_started_epoch` 至 `finished_epoch` 累加；不含环境启动等待） |",
             retry_row,
             f"| 证据 | {'；'.join('`' + str(path) + '`' for path in evidence)} |", "",
             "## 测试失败原因与数量", ""]
    lines.extend(_failure_table(_failure_rows(
        [row for row in counted if not records.is_successful(row)], reason_labels, category_labels)))
    for heading, body in sections:
        lines.extend(["", f"## {heading}", "", body.strip()])
    lines.extend(["", "## 开发阶段失败原因与数量", ""])
    lines.extend(_failure_table(_failure_rows(
        [row for row in developments if not records.is_successful(row)],
        reason_labels, category_labels)))
    lines.extend(["", "## 用时口径", "",
                  "“Agent有效执行耗时”按已完成评估回合逐轮累加 `finished_epoch − evaluation_started_epoch`，"
                  "包含该回合实际执行与失败耗时，不含仿真环境启动等待或未完成/中断回合的等待时间。"
                  "启动失败和评价后中断仅保留次数，不计入用时或成功率分母，需按声明的未计分重试上限重跑。"
                  f"未满{planned}轮的任务仅报告已完成评估回合的合计，不外推总耗时。", ""])
    return "\n".join(lines)


def write_task_report(experiment, *, task_id, label, filename="REPORT.md",
                      summary=None, episodes=None, **kwargs):
    """Render the task ledger from one experiment snapshot and write it beside the episodes."""
    definition = json.loads((experiment.directory / "experiment.json").read_text(encoding="utf-8"))
    episodes = experiment.episodes() if episodes is None else episodes
    summary = experiment.summary(episodes=episodes) if summary is None else summary
    text = render_task_report(task_id=task_id, label=label, summary=summary,
                              episodes=episodes, definition=definition, **kwargs)
    path = Path(experiment.directory) / filename
    path.write_text(text, encoding="utf-8", newline="\n")
    return path
