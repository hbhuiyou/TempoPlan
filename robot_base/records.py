"""Canonical first-success records shared by experiment lifecycles and studies."""
import json
from pathlib import Path

from .evaluation import score_episode
from .io import sha256


def has_first_success(freeze):
    """Return True when a parsed freeze.json names a first successful run."""
    return (isinstance(freeze, dict) and isinstance(freeze.get("first_success"), str)
            and bool(freeze["first_success"].strip()))


def _read_json(path, root):
    path = path.resolve(strict=True)
    if not path.is_relative_to(root) or not path.is_file():
        raise ValueError(f"Expected a record inside {root}: {path}")
    return json.loads(path.read_text(encoding="utf-8"))


def _actions_passed(directory):
    path = (directory / "events.jsonl").resolve(strict=True)
    if not path.is_relative_to(directory) or not path.is_file():
        return False
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            event = json.loads(line)
            if not isinstance(event, dict) or not isinstance(event.get("event"), str):
                return False
            if event["event"] == "action" and (
                    event.get("success") is not True or event.get("status") != "completed"):
                return False
    return True


def _visual_evidence_matches(directory, evidence, hashes):
    if not isinstance(evidence, list) or not evidence or not isinstance(hashes, dict):
        return False
    reviewed_paths = set()
    for name in evidence:
        if not isinstance(name, str) or not name:
            return False
        path = (directory / name).resolve(strict=True)
        if not path.is_relative_to(directory) or not path.is_file():
            return False
        relative = path.relative_to(directory).as_posix()
        if relative not in reviewed_paths and hashes.get(relative) != sha256(path):
            return False
        reviewed_paths.add(relative)
    return reviewed_paths == hashes.keys()


def success_record(directory):
    """Return a completed development record whose archived evidence still verifies."""
    try:
        directory = Path(directory).resolve(strict=True)
        freeze_path = directory / "freeze.json"
        frozen = _read_json(freeze_path, directory)
        if not has_first_success(frozen):
            return None
        run = frozen["first_success"]
        location = Path(run)
        if (location.is_absolute() or len(location.parts) != 4
                or location.parts[:2] != ("episodes", "development")
                or not location.name.startswith("attempt_") or location.as_posix() != run):
            return None
        episode_directory = directory / location
        if episode_directory.resolve(strict=True) != episode_directory:
            return None
        episode_file = episode_directory / "episode.json"
        episode = _read_json(episode_file, episode_directory)
        if (not isinstance(episode, dict) or episode.get("run") != run
                or episode.get("phase") != "development" or episode.get("status") != "completed"
                or episode.get("layout_id") != location.parts[2]
                or episode.get("evaluation_started") is not True or episode.get("failure_category")):
            return None

        definition = (directory / "experiment.json").resolve(strict=True)
        spec = _read_json(definition, directory)["spec"]
        layouts = spec["development_layouts"]
        if not isinstance(layouts, list) or episode["layout_id"] not in layouts:
            return None
        if (sha256(definition) != frozen.get("definition_sha256")
                or episode.get("definition_sha256") != frozen["definition_sha256"]
                or not isinstance(frozen.get("sources"), dict) or not frozen["sources"]
                or episode.get("source_hashes") != frozen["sources"]
                or not isinstance(frozen.get("policy"), dict) or not frozen["policy"]
                or episode.get("policy") != frozen["policy"]):
            return None

        evaluator, review, score = (episode[key] for key in ("evaluator", "visual_review", "score"))
        if not all(isinstance(field, dict) for field in (evaluator, review, score)):
            return None
        if evaluator.get("passed") is not True or not _actions_passed(episode_directory):
            return None
        elapsed = episode["elapsed_sim_s"]
        deadline = spec["original_deadline_s"]
        development_budget = spec["development_budget_s"]
        if any(type(value) not in (int, float) for value in (elapsed, deadline, development_budget)):
            return None
        recalculated = score_episode(
            evaluator_passed=True, action_error=False, elapsed_sim_s=elapsed,
            original_deadline_s=deadline, development_budget_s=development_budget,
            visual_verdict=review["verdict"], required_verdict=spec["required_verdict"],
            visual_evidence=review["evidence"], review_source=review["source"],
        )
        if not recalculated["success_within_original_deadline"]:
            return None
        for key, expected in recalculated.items():
            recorded = score.get(key)
            if recorded != expected or (isinstance(expected, bool) and recorded is not expected):
                return None
        if not _visual_evidence_matches(episode_directory, review["evidence"],
                                        episode.get("visual_evidence_sha256")):
            return None
    except (OSError, ValueError, KeyError, TypeError, OverflowError, RuntimeError):
        return None
    return {"run": run, "freeze": str(freeze_path), "episode": str(episode_file)}


def require_success(directory):
    """Raise unless the directory holds a verifiable first-success record."""
    record = success_record(directory)
    if record is None:
        raise ValueError("No verifiable development success under " + str(directory))
    return record
