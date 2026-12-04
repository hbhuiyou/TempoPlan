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
    "tasks/screw_tighten/PROMPT.md": (
        "883665e49ad5c152402cb90d679f89e8f5660df5c8e75aac1ec5310198e5f8f0",
        "5f58d5358a63fa9cd1abc1553229b51d9c5eeb5f3eb86a24491aae29aeb294ea",
    ),
    "tasks/screw_tighten/run.py": (
        "b8c08bee107ad352cefbfda663f94bcd9342860f85e46e870c6a17a0c86112d6",
        "de505929e682c4017c0645d5e46ada21d81158f1c16a8ddec0713e6caa67bc03",
    ),
    "tasks/thermal_open/run.py": (
        "312ba2bfc12cc5768d87a3bce5503da6639f5cccc4dd01f6818c0f380696dd9a",
        "b559e16253b2e25caa6a71ca05bba5de0919e64d458236bac1e9e6c93e75aa8b",
    ),
    "tasks/transfer_tube/run.py": (
        "e501bc9182440f8ba7d3293706efe08d670abfba36ceef5c562381f674fcef01",
        "48a0caefb84718cf620d1de9ad00038d9322d0848a82af9d4b2aa9af7f4ba41a",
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
