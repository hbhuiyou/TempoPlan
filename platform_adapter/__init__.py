"""LabUtopia platform adapters and native package setup."""

from importlib import import_module
import sys

import tasks


def load_labutopia(repo):
    """Make native modules available before Isaac Sim starts."""
    sys.path.insert(0, str(repo))
    # Local entry points and native task modules share the Python package name.
    tasks.__path__.append(str(repo / "tasks"))
    # Load the native namespaces before Kit adds its own utils package.
    for namespace in ("utils", "factories", "robots"):
        import_module(namespace)
