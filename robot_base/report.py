"""Per-task Markdown ledger rendered from one experiment directory."""
import json
from datetime import datetime, timezone
from pathlib import Path

from . import records

DEFAULT_EVIDENCE = ("experiment.json", "freeze.json", "summary.json", "episodes/")
DEFAULT_CATEGORY_LABELS = {
    "time_limit": "Task deadline exceeded",
    "endpoint_retry_required": "TCP endpoint recovery incomplete",
    "tracking_retry_required": "TCP tracking recovery incomplete",
    "tcp_retry_required": "TCP action recovery incomplete",
    "task_evaluator": "Native task criteria failed",
    "visual_review": "Final visual review failed",
    "execution_error": "Action execution error",
    "infrastructure_before_start": "Infrastructure failure before evaluation",
    "infrastructure_after_start": "Infrastructure failure after evaluation started",
    "evidence_archive": "Evidence archive failure",
    "interrupted": "Interruption after evaluation started",
    "unclassified": "Unclassified failure",
}


def _duration(seconds):
    if seconds is None:
        return "Not measured"
    total = int(round(seconds))
    hours, remainder = divmod(total, 3600)
    minutes, seconds = divmod(remainder, 60)
    if hours:
        return f"{hours} h {minutes} min {seconds:02d} s"
    if minutes:
        return f"{minutes} min {seconds:02d} s"
    return f"{seconds} s"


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
    return f"{_moment(epoch, tz)} (UTC {moment.isoformat()})"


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
        return ["None."]
    return ["| Failure reason | Count | Record code |", "|---|---:|---|", *rows]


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

    completion = f"{scored}/{planned}" if planned else str(scored)
    rate_text = f"**{successes}/{scored} = {rate:.2%}** ({failures} failed)" if scored else "**Not measured**"
    before_start = sum(row.get("failure_category") == "infrastructure_before_start" for row in tests)
    retry_row = f"| Startup failures / interruptions after evaluation started | {before_start} / {len(interrupted)}"
    after_start = sum(row.get("failure_category") == "infrastructure_after_start" for row in tests)
    if after_start:
        retry_row += f" (infrastructure failures after evaluation started: {after_start})"
    archive_failures = sum(row.get("failure_category") == "evidence_archive" for row in tests)
    if archive_failures:
        retry_row += f" (evidence archive failures: {archive_failures})"
    retry_row += ". Unscored. Retry within the declared limit. |"
    sim = summary.get("test_sim_s")
    sim_text = (f"{sim:.2f} s ({summary.get('test_sim_measured_attempts', 0)} measured episodes)"
                if scored and isinstance(sim, (int, float)) else "Not measured")
    wall_text = (_duration(summary.get("test_wall_s"))
                 if scored and isinstance(summary.get("test_wall_s"), (int, float)) else "Not measured")
    calibration_text = (_duration(summary.get("calibration_wall_s"))
                        if isinstance(summary.get("calibration_wall_s"), (int, float)) else "Not measured")
    interval = summary.get("confidence_interval_95")
    interval_text = (f"{interval[0]:.2%}–{interval[1]:.2%}"
                     if isinstance(interval, (list, tuple)) and len(interval) == 2 else "Not measured")
    heading = title or f"{label} (`{task_id}`) — Task report"
    development_rounds = summary.get("development_rounds", 0)
    development_time = _duration(summary.get("development_wall_s"))
    first_success_time = _moment_pair(first_success["finished_epoch"], tz) if first_success else "Not measured"
    lines = [f"# {heading}", "", "## Conclusion", "",
             f"Completed {completion} formal episodes. Success rate under the original evaluation is {rate_text}. "
             f"Development took **{development_rounds} episodes and {development_time}**. "
             "Startup failures and interruptions after evaluation began are unscored and can be retried within the declared limit.",
             "", "## Metrics", "",
             "| Metric | Value |", "|---|---|",
             f"| Development episodes / wall time | {development_rounds} / {development_time} |",
             f"| Development start | {_moment_pair(start_epoch, tz) if start_epoch else 'Not measured'} |",
             f"| First success | {first_success_time} |",
             f"| Development time to first success | {_duration(summary.get('first_success_wall_s'))} |",
             f"| First test attempt start | {_moment(first_test_start, tz) if first_test_start else 'Not measured'} |",
             f"| Test result | {successes}/{scored} successful, {planned} planned |",
             f"| Simulation time | {sim_text} |",
             f"| End-to-end test wall time | {wall_text} |",
             f"| Calibration time | {calibration_text} |",
             f"| Wilson 95% interval | {interval_text} |",
             f"| Agent execution time | {_duration(effective) if timed else 'Not measured'} |",
             retry_row,
             f"| Evidence | {', '.join('`' + str(path) + '`' for path in evidence)} |", "",
             "## Test failures by reason", ""]
    lines.extend(_failure_table(_failure_rows(
        [row for row in counted if not records.is_successful(row)], reason_labels, category_labels)))
    for heading, body in sections:
        lines.extend(["", f"## {heading}", "", body.strip()])
    lines.extend(["", "## Development failures by reason", ""])
    lines.extend(_failure_table(_failure_rows(
        [row for row in developments if not records.is_successful(row)],
        reason_labels, category_labels)))
    lines.extend(["", "## Timing definitions", "",
                  "Agent execution time sums `finished_epoch − evaluation_started_epoch` across scored episodes, "
                  "including completed failures. It excludes simulator startup and time spent waiting on interrupted attempts. "
                  "Startup failures and interruptions after evaluation started are counted separately and excluded from measured time "
                  "and the success-rate denominator. Retry them within the declared unscored-attempt limit. "
                  "Timing totals cover only completed evaluations.", ""])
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
