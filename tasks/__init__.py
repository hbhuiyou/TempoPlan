"""LabUtopia simulation task package."""

from importlib import import_module
import sys


def load_labutopia(repo):
    """Make native modules available before Isaac Sim starts."""
    sys.path.insert(0, str(repo))
    # Local entry points and native task modules share the Python package name.
    __path__.append(str(repo / "tasks"))
    # Load the native namespaces before Kit adds its own utils package.
    for namespace in ("utils", "factories", "robots"):
        import_module(namespace)
