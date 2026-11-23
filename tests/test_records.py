"""The first-success predicate is shared by experiments and studies."""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from robot_base.records import has_first_success, require_success, success_record


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding="utf-8")


class SuccessRecordTests(unittest.TestCase):
    def test_freeze_without_first_success_is_not_a_record(self):
        self.assertFalse(has_first_success({}))
        self.assertFalse(has_first_success({"first_success": None}))
        self.assertTrue(has_first_success({"first_success": "episodes/development/dev/attempt_000"}))

    def test_record_requires_the_episode_and_the_original_deadline(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            run = "episodes/development/dev/attempt_000"
            write(root / "freeze.json", {"first_success": run})
            self.assertIsNone(success_record(root))
            write(root / run / "episode.json", {"score": {"success_within_original_deadline": False}})
            self.assertIsNone(success_record(root))
            write(root / run / "episode.json", {"score": {"success_within_original_deadline": True}})
            record = success_record(root)
            self.assertEqual(record["run"], run)
            self.assertTrue(Path(record["episode"]).is_file())

    def test_record_cannot_escape_the_experiment_directory(self):
        with TemporaryDirectory() as directory:
            root = Path(directory) / "experiment"
            outside = Path(directory) / "outside"
            write(outside / "episode.json", {"score": {"success_within_original_deadline": True}})
            write(root / "freeze.json", {"first_success": "../outside"})
            self.assertIsNone(success_record(root))

    def test_require_success_reports_missing_records(self):
        with TemporaryDirectory() as directory:
            with self.assertRaisesRegex(ValueError, "No verifiable development success"):
                require_success(Path(directory))
