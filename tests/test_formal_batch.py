import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from formal_testing import FormalBatch
from formal_testing import __main__ as formal
from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.io import sha256, write_json
from robot_base.qualification import calibrate
from robot_base.records import RecordError
from robot_base.session import Action
from robot_base.testing import SimulatedPlatform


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
        spec = ExperimentSpec(("dev_0",), ("test_200",), .5, "goal_verified",
                              {"model": "test", "layout_seeds": {"dev_0": 100, "test_200": 200}})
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

    def test_labutopia_checks_and_delivers_the_actual_declared_seed(self):
        seeds = self.root / "seeds.json"
        self.origin.run("development", "dev_0", **self.options)
        write_json(seeds, {"different_label": 100})
        with self.assertRaisesRegex(ValueError, "outside the development"):
            formal.declare(self.origin, "new", seeds)
        write_json(seeds, {"test_400": 913})
        batch = formal.declare(self.origin, "new", seeds)

        for task, option in (("shake", "_run_shake"), ("pour_liquid", "_run_pour")):
            with self.subTest(task=task), patch.object(formal, option) as launch:
                formal.run(batch, task, "test_400")
                args = launch.call_args.args
                self.assertEqual(args[:3], (batch, "test_400", 913))
                self.assertTrue(args[4].is_relative_to(batch.directory / "launches"))
                with self.assertRaisesRegex(ValueError, "Undeclared"):
                    formal.run(batch, task, "test_200")
                self.assertEqual(launch.call_count, 1)

    def test_shake_reuses_original_runner_with_new_adapter_seed(self):
        from tasks.shake import protocol, run

        self.origin.run("development", "dev_0", **self.options)
        batch = FormalBatch.declare(self.origin, "new", ["test_400"], layout_data={"test_400": 913})
        definition = batch.verify()
        definition["source_files"] = ["frozen.py"]
        output = batch.directory / "output"

        def worker(platform, args, directory):
            self.assertIs(experiment.Experiment(args.experiment, batch.root), batch)
            self.assertEqual(protocol.LAYOUTS["test_400"], 913)
            self.assertEqual(directory, output)

        experiment = SimpleNamespace(Experiment=Experiment, run_phase=worker)

        def main():
            self.assertEqual(Path(sys.argv[3]), batch.origin.directory)
            self.assertEqual(sys.argv[5], "test_400")
            experiment.run_phase(None, SimpleNamespace(experiment=Path(sys.argv[3])), output)

        with patch.dict(sys.modules, {"tasks.shake.experiment": experiment}), patch.object(run, "main", main):
            formal._run_shake(batch, "test_400", 913, definition, output, self.source)
        self.assertNotIn("test_400", protocol.LAYOUTS)

    def test_pour_worker_receives_batch_seeds_without_rewriting_the_definition(self):
        from tasks.pour_liquid import test_batch, test_episode

        self.origin.run("development", "dev_0", **self.options)
        batch = FormalBatch.declare(self.origin, "new", ["test_400"], layout_data={"test_400": 913})
        output = batch.directory / "launch" / "output"
        output.parent.mkdir()
        original = (batch.directory / "experiment.json").read_bytes()

        def main():
            experiment, definition = test_batch.verify_experiment(Path(sys.argv[2]))
            self.assertIs(experiment, batch)
            self.assertEqual(definition["spec"]["condition"]["layout_seeds"], {"test_400": 913})
            self.assertEqual(sys.argv[6], "913")
            self.assertTrue(Path(sys.argv[8]).is_file())

        with patch.object(test_episode, "main", main):
            formal._run_pour(batch, "test_400", 913, batch.verify(), output)
        self.assertEqual((batch.directory / "experiment.json").read_bytes(), original)
