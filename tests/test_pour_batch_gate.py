"""The formal pour batch refuses to score without a verifiable development success."""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from tasks.pour_liquid import test_batch
from tasks.pour_liquid.case_memory import build_casebook, load_development_cases


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding="utf-8")


SUCCESS = {"score": {"success_within_original_deadline": True, "deadline_met": True,
                     "visual_passed": True},
           "evaluator": {"passed": True}}


class SuccessRecordGate(unittest.TestCase):
    def test_missing_freeze_is_refused(self):
        with TemporaryDirectory() as directory:
            with self.assertRaises(ValueError) as caught:
                test_batch.verify_experiment(Path(directory))
        self.assertIn("freeze.json", str(caught.exception))

    def test_freeze_without_first_success_is_refused(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            write(root / "freeze.json", {"sources": {}})
            with self.assertRaises(ValueError):
                test_batch.verify_experiment(root)

    def test_first_success_episode_record_must_exist(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            write(root / "freeze.json", {"first_success": "episodes/development/dev_00/attempt_000"})
            with self.assertRaises(ValueError):
                test_batch.verify_experiment(root)

    def test_first_success_must_finish_within_the_original_deadline(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            run = "episodes/development/dev_00/attempt_000"
            write(root / "freeze.json", {"first_success": run})
            write(root / run / "episode.json", {"score": {"success_within_original_deadline": False}})
            with self.assertRaises(ValueError):
                test_batch.verify_experiment(root)

    def test_success_flag_alone_does_not_pass_the_base_gate(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            run = "episodes/development/dev_00/attempt_000"
            write(root / "freeze.json", {"first_success": run})
            write(root / run / "episode.json", dict(SUCCESS, phase="development", layout_id="dev_00"))
            with self.assertRaisesRegex(ValueError, "schema version"):
                test_batch.verify_experiment(root)

    def test_own_development_episode_is_the_default_case_reference(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            run = "episodes/development/dev_00/attempt_000"
            write(root / "freeze.json", {"first_success": run})
            write(root / run / "episode.json", dict(SUCCESS, phase="development", layout_id="dev_00"))
            cases = load_development_cases(root)
            self.assertEqual([case["case_id"] for case in cases],
                             [f"development:{root.name}:attempt_000"])
            self.assertTrue(cases[0]["native_passed"] and cases[0]["within_deadline"])
            self.assertEqual(len(build_casebook(cases, [])["success_cases"]), 1)


if __name__ == "__main__":
    unittest.main()
