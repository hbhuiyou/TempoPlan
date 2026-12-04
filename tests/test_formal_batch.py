import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from formal_testing import FormalBatch
from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.io import sha256, write_json
from robot_base.qualification import calibrate
from robot_base.records import RecordError
from robot_base.session import Action
from robot_base.testing import SimulatedPlatform
from tasks import formal_batch, workflow


def policy(session):
    observation = session.observe(["inspection"])
    session.execute(Action("hold", {"seconds": .05}), measurement_id=observation["measurement_id"])


def review(observe):
    frame = observe(["inspection"])["cameras"]["inspection"]["rgb"]
    return VisualReview("goal_verified", (str(frame),), "independent")


class FormalBatchTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.source = self.root / "frozen.py"
        self.source.write_text("motion_parameter = 1\n", encoding="utf-8")
        self.platform = SimulatedPlatform()
        self.arm = ContinuousController(self.platform, {
            "position_m": [0., 0., .1], "quaternion_wxyz": [1., 0., 0., 0.],
        }, gripper=self.platform)
        identity = {"platform": "stub", "robot": "arm", "adapter_revision": "1",
                    "configuration": {"asset": "test-v1"}}
        qualification = calibrate(self.root / "calibration", self.arm, self.platform, identity,
                                  translation_world_m=[.01, 0., 0.], rotation_vector_world_rad=[0., 0., .03],
                                  speed_m_s=.1, angular_speed_rad_s=.5, position_tolerance_m=.005,
                                  orientation_tolerance_rad=.02)
        spec = ExperimentSpec(("dev_0",), ("test_200",), .5, "goal_verified", {"model": "test"})
        self.origin = Experiment.create(
            self.root / "run", self.root, spec,
            source_files=[self.source, self.root / "AGENTS.md"], qualification=qualification,
        )
        self.options = dict(arm=self.arm, platform=self.platform, identity=identity, policy=policy, review=review)

    def test_new_batch_reuses_existing_success_without_touching_old_layouts(self):
        with self.assertRaises(RecordError):
            FormalBatch.declare(self.origin, "new", ["test_400"])
        self.origin.run("development", "dev_0", **self.options)
        paths = [self.origin.directory / name for name in ("experiment.json", "freeze.json")]
        paths.append(Path(self.origin.test_ready()["episode"]))
        original = [path.read_bytes() for path in paths]
        self.origin.run("test", "test_200", **self.options)
        batch = FormalBatch.declare(self.origin, "new", ["test_400", "test_410"])
        with self.assertRaisesRegex(ValueError, "not declared"):
            batch.run("test", "test_200", **self.options)
        self.assertTrue(batch.run("test", "test_400", **self.options)["score"]["success_within_original_deadline"])
        with self.assertRaisesRegex(ValueError, "already has a scored"):
            batch.run("test", "test_400", **self.options)
        self.assertEqual(self.platform.layout_ids, ["dev_0", "test_200", "test_400"])
        self.assertEqual([path.read_bytes() for path in paths], original)
        self.assertEqual(batch.summary()["development_rounds"], 1)
        self.assertEqual(batch.summary()["scored_tests"], 1)
        self.assertEqual(batch.summary()["incomplete_tests"], 1)
        self.assertEqual(self.origin.summary()["planned_tests"], 1)

    def test_requires_unchanged_code_evidence_and_batch_layouts(self):
        self.origin.run("development", "dev_0", **self.options)
        batch = FormalBatch.declare(self.origin, "new", ["test_400"])
        definition_path = batch.directory / "experiment.json"
        original_definition = definition_path.read_bytes()
        definition = json.loads(original_definition)
        definition["spec"]["test_layouts"] = ["test_401"]
        write_json(definition_path, definition)
        with self.assertRaisesRegex(ValueError, "batch layouts"):
            batch.check_layout("test_401")
        definition_path.write_bytes(original_definition)
        original_source = self.source.read_bytes()
        self.source.write_text("motion_parameter = 2\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "files changed"):
            batch.check_layout("test_400")
        self.source.write_bytes(original_source)
        evidence = Path(self.origin.test_ready()["episode"]).parent / "events.jsonl"
        evidence.write_text("{}\n", encoding="utf-8")
        with self.assertRaises(RecordError):
            batch.check_layout("test_400")
        self.assertEqual(self.platform.layout_ids, ["dev_0"])

    def test_documentation_edits_reuse_a_legacy_first_success(self):
        guide = self.root / "AGENTS.md"
        guide.write_text("Original instructions", encoding="utf-8")
        prompt = self.root / "PROMPT.md"
        prompt.write_text("Fixed task prompt", encoding="utf-8")
        definition_path = self.origin.directory / "experiment.json"
        definition = json.loads(definition_path.read_text(encoding="utf-8"))
        self.assertNotIn(guide.name, definition["source_files"])
        definition["source_files"].extend((guide.name, prompt.name))
        write_json(definition_path, definition)
        sources = {**self.origin._sources(definition), guide.name: sha256(guide)}
        with patch.object(self.origin, "_sources", return_value=sources):
            self.origin.run("development", "dev_0", **self.options)

        record = self.origin.test_ready()
        first_success_files = (definition_path, Path(record["freeze"]), Path(record["episode"]))
        original = [path.read_bytes() for path in first_success_files]
        guide.write_text("Translated instructions", encoding="utf-8")
        batch = FormalBatch.declare(self.origin, "new", ["test_400"])
        self.origin.run("test", "test_200", **self.options)
        guide.unlink()
        self.assertTrue(batch.run("test", "test_400", **self.options)["score"]["success_within_original_deadline"])
        self.assertEqual([path.read_bytes() for path in first_success_files], original)

        fixed_prompt = prompt.read_bytes()
        prompt.write_text("Changed task prompt", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "files changed: PROMPT.md"):
            batch.verify()
        prompt.write_bytes(fixed_prompt)
        snapshot = self.origin.directory / "source_snapshot" / guide.name
        snapshot.write_text("Tampered snapshot", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Frozen source snapshot changed: AGENTS.md"):
            batch.verify()

    def test_layout_payload_belongs_to_the_formal_batch(self):
        self.origin.run("development", "dev_0", **self.options)
        batch = FormalBatch.declare(self.origin, "new", ["test_400"], layout_data={"test_400": 400})
        self.assertEqual(batch.layout_data(), {"test_400": 400})
        self.assertFalse((self.origin.directory / "layouts.json").exists())
        write_json(batch.directory / "layouts.json", {"test_400": 410})
        with self.assertRaisesRegex(ValueError, "layout data changed"):
            batch.run("test", "test_400", **self.options)

    def test_autobio_seed_overlap_checks_reset_values(self):
        seed_file = self.root / "seeds.json"
        args = SimpleNamespace(seed_file=seed_file)
        write_json(seed_file, ["test_0", 400])
        with self.assertRaisesRegex(ValueError, "overlap"):
            formal_batch._layouts(args, self.origin)
        write_json(seed_file, {"seeds": ["test_00400", 410]})
        self.assertEqual(formal_batch._layouts(args, self.origin), ["test_400", "test_410"])

    def test_cli_supplies_only_the_batch_entry_and_preserves_frozen_module_identity(self):
        batch = Mock(origin=self.origin, root=self.origin.root)
        original_open, original_report, argv = workflow.open_frozen, workflow.report, sys.argv

        def frozen_cli(name, *, run_name, alter_sys):
            self.assertEqual((name, run_name, alter_sys), ("tasks.screw_tighten.run", "__main__", True))
            self.assertEqual(sys.argv[1:], ["test", "test_400", "--directory", str(self.origin.directory.parent)])
            self.assertIs(workflow.open_frozen(self.origin.directory, self.origin.root, "test_400"), batch)
            self.assertIs(workflow.report, formal_batch._report)

        with patch.object(formal_batch, "_read", return_value={"policy": {"module": "__main__"}}), \
                patch.object(formal_batch.runpy, "run_module", side_effect=frozen_cli) as launch:
            formal_batch.run_frozen_task(batch, "screw_tighten", "test_400")
            launch.assert_called_once()
        batch.check_layout.assert_called_once_with("test_400")
        self.assertIs(workflow.open_frozen, original_open)
        self.assertIs(workflow.report, original_report)
        self.assertIs(sys.argv, argv)
