"""Locate the project and expose the external Pipette platform to its bridge."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
PIPETTE = Path('/root/Pipette')


def inside(path):
    path = Path(path).resolve()
    if not path.is_relative_to(ROOT):
        raise ValueError('Output must stay under Coding Agent')
    return path


def add_pipette():
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(PIPETTE / 'Scripts'))
