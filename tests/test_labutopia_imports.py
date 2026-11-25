from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


class LabUtopiaImportTests(unittest.TestCase):
    def test_local_entry_points_and_native_tasks_share_the_package(self):
        root = Path(__file__).resolve().parents[1]
        with TemporaryDirectory() as directory:
            repo = Path(directory)
            for package in ("utils", "tasks", "factories", "robots"):
                (repo / package).mkdir()
            (repo / "tasks/shake_task.py").touch()
            (repo / "tasks/pickpour_task.py").touch()
            (repo / "factories/task_factory.py").write_text(
                "from tasks import pickpour_task, shake_task\n", encoding="utf-8"
            )
            script = """
from pathlib import Path
import sys

from platform_adapter import load_labutopia
from tasks.shake import run as shake_run
from tasks.pour_liquid import run, test_episode

assert 'isaacsim' not in sys.modules
assert shake_run.load_labutopia is load_labutopia
assert run.load_labutopia is load_labutopia
assert test_episode.load_labutopia is load_labutopia

repo = Path(sys.argv[1])
load_labutopia(repo)
from factories.task_factory import pickpour_task, shake_task

assert Path(shake_task.__file__).parent == repo / 'tasks'
assert Path(pickpour_task.__file__).parent == repo / 'tasks'
"""
            result = subprocess.run(
                [sys.executable, "-c", script, str(repo)],
                cwd=root,
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
