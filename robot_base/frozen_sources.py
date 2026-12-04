"""Identify live execution inputs and verify archived source snapshots."""

import hashlib
from pathlib import Path

from .io import sha256


def is_documentation(name):
    """Operational prompts remain execution inputs even when written in Markdown."""
    path = Path(name)
    return (
        path.suffix.lower() in {".md", ".rst"}
        and path.name.lower() not in {"prompt.md", "prior_protocol.md"}
    )


# Exact release transitions for the documentation exemption and English report rollout.
# The source snapshot still has to match its original, byte-for-byte hash.
_RELEASE_UPDATES = {
    "examples/minimal_task.py": (
        "d76b7df39ab53c342d42d89cfbabb200aebc9d8c62a4f68796156c296206047f",
        "a4027ad2fe051f80a3ce65184d654170570c65f8b5d5290c0149faefbaff4b9c",
    ),
    "robot_base/experiment.py": (
        "6a43af5451f0f0ae06a4e8495f3dd0e0dbde47d5de0d5441a7ab8b90d3c2a1c2",
        "fb06ddd4f1185727cd8d9465248927393b86821ace3c73a53d70e9b58dd822f9",
    ),
    "robot_base/report.py": (
        "0b6afcb436983d32d33d81dd1669450beb0982b408772734a30dcf0bac047b0a",
        "39b12d2619d4c415f41742d264f3c7385551f3d8e0c762c749a2782bfe8ca802",
    ),
}


def _normalized_sha256(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def verify_frozen_sources(*, sources, current, snapshot_file, live_file, error):
    """Verify the whole archive and compare the live execution inputs."""
    expected = {name for name in sources if name in current or not is_documentation(name)}
    if expected != current.keys():
        raise ValueError(error)
    for name, digest in sources.items():
        archived = snapshot_file(name)
        if sha256(archived) != digest:
            raise ValueError(f"Frozen source snapshot changed: {name}")
        if name in expected and current[name] != digest:
            allowed = _RELEASE_UPDATES.get(name)
            if allowed is None or (_normalized_sha256(archived), _normalized_sha256(live_file(name))) != allowed:
                raise ValueError(f"{error}: {name}")
