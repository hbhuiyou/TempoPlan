"""Canonical success records and attempt-state predicates for experiments and studies."""
import json
import math
from pathlib import Path

from .evaluation import score_episode
from .io import sha256


RECORD_SCHEMA_VERSION = 3
ENDPOINT_RETRY_REQUIRED = "endpoint_retry_required"
TRACKING_RETRY_REQUIRED = "tracking_retry_required"
TCP_RETRY_REQUIRED = "tcp_retry_required"
ENDPOINT_RETRY_ACTIONS = frozenset({"move_tcp_pose", "move_relative", "rotate_relative"})
TCP_ACTIONS = ENDPOINT_RETRY_ACTIONS | {"hold"}
_LEGACY_RETRY_FLAGS = {
    ENDPOINT_RETRY_REQUIRED: "endpoint_retry_enabled",
    TRACKING_RETRY_REQUIRED: "tracking_retry_enabled",
}
TCP_RETRY_STATUSES = frozenset({ENDPOINT_RETRY_REQUIRED, TRACKING_RETRY_REQUIRED, TCP_RETRY_REQUIRED})


def has_first_success(freeze):
    """Return True when a parsed freeze.json names a first successful run."""
    return (isinstance(freeze, dict) and isinstance(freeze.get("first_success"), str)
            and bool(freeze["first_success"].strip()))


def is_unscored(row):
    """An attempt that neither scores nor consumes the layout's formal slot."""
    return (row.get("status") == "infrastructure_error"
            or row.get("failure_category") == "interrupted"
            or row.get("evaluation_started") is not True)


def is_scored(row):
    """An attempt that enters the success-rate denominator."""
    return (row.get("evaluation_started") is True
            and row.get("status") in {"completed", "execution_error"}
            and not is_unscored(row))


def is_successful(row):
    """A completed attempt whose archived score passes the original deadline."""
    return (row.get("status") == "completed" and not row.get("failure_category")
            and bool(row.get("score", {}).get("success_within_original_deadline")))


class RecordError(ValueError):
    """A first-success record that cannot be verified, with the concrete reason."""


def _read_json(path, root):
    path = path.resolve(strict=True)
    if not path.is_relative_to(root) or not path.is_file():
        raise RecordError(f"Expected a record inside {root}: {path}")
    return json.loads(path.read_text(encoding="utf-8"))


def _check_retry_evidence(event):
    details = event.get("details")
    if event.get("success") is not False or not isinstance(details, dict):
        raise RecordError("events.jsonl does not confirm a failed TCP move")
    if event["status"] == ENDPOINT_RETRY_REQUIRED:
        stable = details.get("endpoint_stable")
        if (type(stable) is not bool or details.get("settled") is not False
                or (event.get("tcp_retry_enabled") is not True and not stable)):
            raise RecordError("events.jsonl does not confirm a missed endpoint")
    elif event["status"] == TRACKING_RETRY_REQUIRED:
        error = details.get("path_position_error_m")
        limit = details.get("path_position_limit_m")
        if (type(error) not in (int, float) or type(limit) not in (int, float)
                or not math.isfinite(error) or not math.isfinite(limit) or not error > limit > 0):
            raise RecordError("events.jsonl does not confirm a TCP path tracking limit was exceeded")
    elif not event.get("stop_reason") or not event.get("end_tcp_pose"):
        raise RecordError("events.jsonl does not document a TCP stop and measured pose")


def _allows_tcp_retry(event, status):
    if event.get("tcp_retry_enabled") is True:
        return event["action"] in TCP_ACTIONS
    flag = _LEGACY_RETRY_FLAGS.get(status)
    return flag is not None and event["action"] in ENDPOINT_RETRY_ACTIONS and event.get(flag) is True


def _actions_passed(directory, expected_sha256):
    try:
        path = (directory / "events.jsonl").resolve(strict=True)
    except OSError as exc:
        raise RecordError("events.jsonl is missing") from exc
    if not path.is_relative_to(directory) or not path.is_file():
        raise RecordError("events.jsonl is missing")
    if sha256(path) != expected_sha256:
        raise RecordError("events.jsonl does not match the archived hash")
    pending = None
    measurement = None
    active_plan = None
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            event = json.loads(line)
            if not isinstance(event, dict) or not isinstance(event.get("event"), str):
                raise RecordError("events.jsonl contains a malformed event")
            if event["event"] == "observation":
                measurement = event.get("measurement_id")
                active_plan = None
            if event["event"] != "action":
                continue
            status = event.get("status")
            arm = event.get("arm")
            source = event.get("measurement_id")
            plan_id = event.get("plan_id")
            plan = (arm, plan_id, source) if isinstance(plan_id, str) and plan_id else None
            fresh = isinstance(measurement, str) and bool(measurement) and source == measurement
            same_plan = plan is not None and plan == active_plan
            correcting = pending is not None
            needs_retry = status in TCP_RETRY_STATUSES
            if correcting or needs_retry:
                if ((needs_retry and not _allows_tcp_retry(event, status))
                        or not (fresh or (same_plan and not correcting))
                        or (correcting and (arm != pending[0] or source == pending[1]
                                            or not _allows_tcp_retry(event, pending[2])))):
                    raise RecordError("events.jsonl contains an invalid TCP retry")
                if needs_retry:
                    _check_retry_evidence(event)
                    pending = arm, source, status
                    measurement = None
                    active_plan = None
                    continue
                pending = None
            if event.get("success") is not True or status != "completed":
                raise RecordError("events.jsonl contains a failed action")
            active_plan = plan if (fresh or same_plan) and not correcting else None
            measurement = None
    if pending is not None:
        kind = {ENDPOINT_RETRY_REQUIRED: "endpoint", TRACKING_RETRY_REQUIRED: "tracking"}.get(pending[2], "TCP")
        raise RecordError(f"events.jsonl contains an unresolved {kind} retry")
    return True


def _visual_evidence_matches(directory, evidence, hashes):
    if not isinstance(evidence, list) or not evidence or not isinstance(hashes, dict):
        raise RecordError("visual evidence or its hash list is missing")
    reviewed_paths = set()
    for name in evidence:
        if not isinstance(name, str) or not name:
            raise RecordError("visual evidence contains a non-path entry")
        if Path(name).is_absolute():
            raise RecordError(f"visual evidence must be relative to the attempt directory: {name}")
        try:
            path = (directory / name).resolve(strict=True)
        except OSError as exc:
            raise RecordError(f"visual evidence is missing: {name}") from exc
        if not path.is_relative_to(directory) or not path.is_file():
            raise RecordError(f"visual evidence escapes the attempt directory: {name}")
        relative = path.relative_to(directory).as_posix()
        if relative not in reviewed_paths and hashes.get(relative) != sha256(path):
            raise RecordError(f"visual evidence changed: {relative}")
        reviewed_paths.add(relative)
    if reviewed_paths != hashes.keys():
        raise RecordError("visual evidence hash list does not match the reviewed images")
    return True


def _record(directory):
    directory = Path(directory).resolve(strict=True)
    freeze_path = directory / "freeze.json"
    if not freeze_path.is_file():
        raise RecordError("freeze.json is missing")
    frozen = _read_json(freeze_path, directory)
    if not has_first_success(frozen):
        raise RecordError("freeze.json does not record a first success")
    run = frozen["first_success"]
    location = Path(run)
    if (location.is_absolute() or len(location.parts) != 4
            or location.parts[:2] != ("episodes", "development")
            or not location.name.startswith("attempt_") or location.as_posix() != run):
        raise RecordError(f"first_success is not a canonical development attempt: {run}")
    episode_directory = directory / location
    if episode_directory.resolve(strict=True) != episode_directory:
        raise RecordError("the first-success attempt directory is not canonical")
    episode_file = episode_directory / "episode.json"
    episode = _read_json(episode_file, episode_directory)
    if not isinstance(episode, dict):
        raise RecordError("episode.json is not an object")
    if episode.get("schema_version") != RECORD_SCHEMA_VERSION:
        raise RecordError(f"expected episode schema version {RECORD_SCHEMA_VERSION}; create a new experiment")
    if (episode.get("run") != run or episode.get("phase") != "development"
            or episode.get("status") != "completed"
            or episode.get("layout_id") != location.parts[2]
            or episode.get("evaluation_started") is not True or episode.get("failure_category")):
        raise RecordError("the first-success episode is not a completed development run")

    definition = (directory / "experiment.json").resolve(strict=True)
    spec = _read_json(definition, directory)["spec"]
    layouts = spec["development_layouts"]
    if not isinstance(layouts, list) or episode["layout_id"] not in layouts:
        raise RecordError("the first-success layout is not a declared development layout")
    if (sha256(definition) != frozen.get("definition_sha256")
            or episode.get("definition_sha256") != frozen["definition_sha256"]
            or not isinstance(frozen.get("sources"), dict) or not frozen["sources"]
            or episode.get("source_hashes") != frozen["sources"]
            or not isinstance(frozen.get("policy"), dict) or not frozen["policy"]
            or episode.get("policy") != frozen["policy"]):
        raise RecordError("the frozen definition, sources or policy differ from the archive")

    evaluator, review, score = (episode[key] for key in ("evaluator", "visual_review", "score"))
    if not all(isinstance(field, dict) for field in (evaluator, review, score)):
        raise RecordError("the archived evaluator, review or score is not an object")
    if evaluator.get("passed") is not True:
        raise RecordError("the archived evaluator did not pass")
    if not episode.get("events_sha256"):
        raise RecordError("the episode is missing events_sha256")
    _actions_passed(episode_directory, episode["events_sha256"])
    elapsed = episode["elapsed_sim_s"]
    deadline = spec["original_deadline_s"]
    if any(type(value) not in (int, float) for value in (elapsed, deadline)):
        raise RecordError("the archived elapsed time or deadline is not numeric")
    try:
        recalculated = score_episode(
            evaluator_passed=True, action_error=False, elapsed_sim_s=elapsed,
            original_deadline_s=deadline,
            visual_verdict=review["verdict"], required_verdict=spec["required_verdict"],
            visual_evidence=review["evidence"], review_source=review["source"],
        )
    except (TypeError, ValueError) as exc:
        raise RecordError(f"the archived score cannot be recomputed: {exc}") from exc
    if not recalculated["success_within_original_deadline"]:
        raise RecordError("the recomputed score is not a success within the original deadline")
    for key, expected in recalculated.items():
        recorded = score.get(key)
        if recorded != expected or (isinstance(expected, bool) and recorded is not expected):
            raise RecordError(f"the archived score is inconsistent with the evidence: {key}")
    _visual_evidence_matches(episode_directory, review["evidence"],
                             episode.get("visual_evidence_sha256"))
    return {"run": run, "freeze": str(freeze_path), "episode": str(episode_file)}


def success_record_diagnosis(directory):
    """Return (record, None) or (None, concrete reason)."""
    try:
        return _record(directory), None
    except RecordError as exc:
        return None, str(exc)
    except (OSError, ValueError, KeyError, TypeError, OverflowError, RuntimeError) as exc:
        return None, f"the record is unreadable: {exc}"


def success_record(directory):
    """Return a completed development record whose archived evidence still verifies."""
    record, _ = success_record_diagnosis(directory)
    return record


def require_success(directory):
    """Raise with the concrete reason unless the directory holds a verifiable record."""
    record, reason = success_record_diagnosis(directory)
    if record is None:
        raise RecordError(f"No verifiable development success under {directory}: {reason}")
    return record
