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
        "bc109b6ea481ceccac073bfca4f3323f82c341c44e047ba22d64126f2d9c4ac8",
        "373a6124e6f3bb7284cd9ba46daafe26f963f1e0710db0aeb097886ab8d98ce9",
    ),
    "robot_base/experiment.py": (
        "208ab5d2b918cf107e9f385b35734a4759c1f90c9d0b76bb37c94254c1d79c3f",
        "50d7fb1ee3677c33dcc4f1eee05a2dd92d7637d758dea80e75465d5f34fb1233",
    ),
    "robot_base/report.py": (
        "5eafd9644d68dfae55db2e16903f9d629fddee22ee074d20227296190e378fd4",
        "1d11975253ad22610e3ea93f4e797663db00787912ae66878c02703dcdae3a2d",
    ),
    "docs/agent_benchmark/PROMPT.md": (
        "0a854b1b334b13a761c0b4e100a8c44647213b63e05b9d4a19ba18478f5366a0",
        "e1271797cfde2d3c9dcbe744c151a2d4a8995c10b8cd71754d5a1f3b348db36b",
    ),
    "tasks/experiment.py": (
        "336532979093b3e95798b2ef23af7fb9e5425067ca1adcb216d6691609e04be3",
        "061183d16b02cb33df681e0d9c0196a18f6407f51afd62d131901987a212e08c",
    ),
    "tasks/close_the_centrifuge_lid/__init__.py": (
        "8f691d72297d08815553996e0af2a72862725cb84e9b50b913d0ee8949bab3da",
        "b194541382304eda1f61b5381aaa46dc0d62fa7a444f72f3053b6a387a05ce0b",
    ),
    "tasks/pick_up_the_pipette/__init__.py": (
        "6ae7faca07b3ac73b2bb5105f3ddfa27dbe7c1736096676e23af567d2b5ded15",
        "b5bb81fdb1f10565e5555772d12555cd858f8bffd0a2a488d736cacf99661861",
    ),
    "tasks/pick_up_the_tube/__init__.py": (
        "5a3c5fbef3b547c60f9e7aab3fb0b4dae7d1f73ebb60522ff17161ab6cbfc89b",
        "388ca583410171dd6f312633fe1088eb21b1e9dae493c23823a8f76f7f82a596",
    ),
    "tasks/place_the_centrifuge_tube_on_the_balance/__init__.py": (
        "5cd1c7978482756829cb10a21278a3acf37cec2f7dccfc3b2f6bbbf9cfa50fdc",
        "c543591e5fbd2b89f12ad2c6dab550c72f630cede005a3e1e2b988b8aca90d30",
    ),
    "tasks/take_out_the_petri_dish/__init__.py": (
        "9a6a2d597f6c6b4831df339fed3ef0a3c10df831713ade9cbf7fdc0352d8fecc",
        "4bdc5f0a6a18668d97b9a484c9e4b746b85175db8fe81d97ed618e52effc3f63",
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
