"""The first-success predicate is shared by experiments and studies."""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from robot_base.evaluation import score_episode
from robot_base.io import sha256
from robot_base.records import (
    RECORD_SCHEMA_VERSION, TCP_RETRY_REQUIRED, has_first_success, require_success, success_record,
)


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding="utf-8")


class SuccessRecordTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.run = "episodes/development/dev/attempt_000"
        self.directory = self.root / self.run
        self.directory.mkdir(parents=True)
        self.episode_path = self.directory / "episode.json"
        self.evidence = self.directory / "final.ppm"
        self.evidence.write_bytes(b"P6\n1 1\n255\n\x00\xff\x00")
        self.events = self.directory / "events.jsonl"
        self.events.write_text(
            json.dumps({"event": "action", "status": "completed", "success": True}) + "\n",
            encoding="utf-8",
        )
        definition = self.root / "experiment.json"
        write(definition, {"spec": {
            "development_layouts": ["dev"], "required_verdict": "verified",
            "original_deadline_s": 1.0,
        }})
        condition = {"definition_sha256": sha256(definition),
                     "policy": {"name": "policy"}, "sources": {"policy.py": "policy-digest"}}
        write(self.root / "freeze.json", {"first_success": self.run, **condition})
        self.episode = {
            "run": self.run, "phase": "development", "status": "completed",
            "schema_version": RECORD_SCHEMA_VERSION, "events_sha256": sha256(self.events),
            "layout_id": "dev", "evaluation_started": True, "elapsed_sim_s": 0.75,
            "definition_sha256": condition["definition_sha256"], "policy": condition["policy"],
            "source_hashes": condition["sources"],
            "evaluator": {"passed": True},
            "visual_review": {"verdict": "verified", "source": "independent", "evidence": ["final.ppm"]},
            "visual_evidence_sha256": {"final.ppm": sha256(self.evidence)},
            "score": score_episode(evaluator_passed=True, action_error=False,
                                   elapsed_sim_s=0.75, original_deadline_s=1.0,
                                   visual_verdict="verified", required_verdict="verified",
                                   visual_evidence=["final.ppm"], review_source="independent"),
        }

    def test_freeze_without_first_success_is_not_a_record(self):
        self.assertFalse(has_first_success({}))
        self.assertFalse(has_first_success({"first_success": None}))
        self.assertFalse(has_first_success({"first_success": []}))
        self.assertTrue(has_first_success({"first_success": "episodes/development/dev/attempt_000"}))

    def test_record_requires_the_complete_episode(self):
        self.assertIsNone(success_record(self.root))
        write(self.episode_path, {"score": {"success_within_original_deadline": True}})
        self.assertIsNone(success_record(self.root))
        write(self.episode_path, self.episode)
        record = require_success(self.root)
        self.assertEqual(record["run"], self.run)
        self.assertEqual(Path(record["episode"]), self.episode_path)

    def test_require_success_reports_the_concrete_reason(self):
        write(self.episode_path, self.episode)
        require_success(self.root)
        self.evidence.unlink()
        with self.assertRaisesRegex(ValueError, "visual evidence is missing"):
            require_success(self.root)

    def test_events_hash_detects_truncation(self):
        write(self.episode_path, self.episode)
        self.assertIsNotNone(success_record(self.root))
        self.events.write_text("", encoding="utf-8")
        self.assertIsNone(success_record(self.root))

    def test_success_record_requires_current_schema_and_events_hash(self):
        write(self.episode_path, {**self.episode, "schema_version": RECORD_SCHEMA_VERSION - 1})
        self.assertIsNone(success_record(self.root))
        write(self.episode_path, {**self.episode, "events_sha256": None})
        self.assertIsNone(success_record(self.root))

    def test_claimed_success_is_checked_against_underlying_results(self):
        for changes in (
            {"phase": "test"}, {"status": "execution_error"}, {"layout_id": "held_out"},
            {"policy": {"name": "other"}}, {"elapsed_sim_s": 1.1},
            {"evaluator": {"passed": False}}, {"evaluator": {"passed": "true"}},
            {"visual_review": {**self.episode["visual_review"], "verdict": "unverified"}},
            {"score": {**self.episode["score"], "deadline_met": False}},
        ):
            with self.subTest(changes=changes):
                write(self.episode_path, self.episode | changes)
                self.assertIsNone(success_record(self.root))

    def test_record_rejects_missing_or_failed_action_feedback(self):
        write(self.episode_path, self.episode)
        self.events.write_text(
            json.dumps({"event": "action", "status": "motion_limit", "success": False}) + "\n",
            encoding="utf-8",
        )
        write(self.episode_path, {**self.episode, "events_sha256": sha256(self.events)})
        self.assertIsNone(success_record(self.root))
        self.events.unlink()
        self.assertIsNone(success_record(self.root))

    def test_hold_recovery_requires_fresh_observation_and_successful_action(self):
        stopped = {"event": "action", "action": "hold", "status": TCP_RETRY_REQUIRED,
                   "success": False, "tcp_retry_enabled": True, "measurement_id": "before",
                   "stop_reason": "TCP hold drift", "end_tcp_pose": {"position_world_m": [.02, 0., 0.]},
                   "details": {}}
        recovered = {**stopped, "status": "completed", "success": True,
                     "stop_reason": None, "measurement_id": "after"}
        evidence = [{"event": "observation", "measurement_id": "before"}, stopped,
                    {"event": "observation", "measurement_id": "after"}]
        for action, allowed in ((None, False), ({**recovered, "measurement_id": "before"}, False),
                                (recovered, True)):
            with self.subTest(action=action):
                rows = evidence if action is None else [*evidence, action]
                self.events.write_text("".join(json.dumps(event) + "\n" for event in rows))
                write(self.episode_path, {**self.episode, "events_sha256": sha256(self.events)})
                self.assertEqual(success_record(self.root) is not None, allowed)

    def test_record_rechecks_image_bytes(self):
        write(self.episode_path, self.episode)
        self.assertIsNotNone(success_record(self.root))
        self.evidence.write_bytes(b"P6\n1 1\n255\n\xff\x00\x00")
        self.assertIsNone(success_record(self.root))
        self.evidence.unlink()
        self.assertIsNone(success_record(self.root))

    def test_record_rejects_absolute_image_paths(self):
        self.episode["visual_review"]["evidence"] = [str(self.evidence)]
        write(self.episode_path, self.episode)
        self.assertIsNone(success_record(self.root))

    def test_review_cannot_reference_an_image_outside_the_episode(self):
        outside = self.root / "other.ppm"
        outside.write_bytes(self.evidence.read_bytes())
        self.episode["visual_review"]["evidence"] = ["../../../../other.ppm"]
        write(self.episode_path, self.episode)
        self.assertIsNone(success_record(self.root))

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
