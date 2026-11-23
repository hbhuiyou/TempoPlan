"""Canonical first-success records shared by experiment lifecycles and studies."""
import json
from pathlib import Path


def has_first_success(freeze):
    """Return True when a parsed freeze.json names a first successful run."""
    return bool(freeze.get("first_success"))


def success_record(directory):
    """Return the verifiable first-success record, or None when it is missing."""
    directory = Path(directory).resolve()
    freeze_path = directory / "freeze.json"
    if not freeze_path.is_file():
        return None
    try:
        frozen = json.loads(freeze_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    run = frozen.get("first_success")
    if not run:
        return None
    episode_path = (directory / run).resolve()
    if not episode_path.is_relative_to(directory):
        return None
    episode_file = episode_path / "episode.json"
    if not episode_file.is_file():
        return None
    try:
        episode = json.loads(episode_file.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not episode.get("score", {}).get("success_within_original_deadline"):
        return None
    return {"run": run, "freeze": str(freeze_path), "episode": str(episode_file)}


def require_success(directory):
    """Raise unless the directory holds a verifiable first-success record."""
    record = success_record(directory)
    if record is None:
        raise ValueError("No verifiable development success under " + str(directory))
    return record
