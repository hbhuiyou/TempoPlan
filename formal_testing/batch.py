"""Run an independent formal layout batch against an existing frozen success."""

from dataclasses import replace
import hashlib
import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory

from robot_base.experiment import Experiment, ExperimentSpec, _read
from robot_base.io import sha256, write_json
from robot_base.report import write_task_report


class FormalBatch(Experiment):
    """Keep the original development evidence and formal batch data in separate directories."""

    @staticmethod
    def _directory(origin, name):
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise ValueError("Use a batch name containing letters, numbers, underscores or hyphens")
        directory = origin.directory / "test_batches" / name
        if directory.resolve() != directory:
            raise ValueError("The formal batch path must stay in its original experiment")
        return directory

    def __init__(self, origin, name):
        self.origin = origin
        self.name = name
        super().__init__(self._directory(origin, name), origin.root)

    @classmethod
    def declare(cls, origin, name, layouts, *, layout_data=None):
        directory = cls._directory(origin, name)
        with origin._lock():
            success = origin.test_ready()
            definition_path = origin.directory / "experiment.json"
            definition = _read(definition_path)
            origin._verify_freeze(definition)
            layouts = list(layouts)
            replace(ExperimentSpec(**definition["spec"]), test_layouts=layouts)
            original_digest = sha256(definition_path)
            definition["spec"]["test_layouts"] = layouts
            if directory.exists():
                raise FileExistsError(f"Choose a new formal batch name: {directory}")
            directory.parent.mkdir(parents=True, exist_ok=True)
            with TemporaryDirectory(prefix=".batch-", dir=directory.parent) as temporary:
                prepared = Path(temporary)
                write_json(prepared / "experiment.json", definition)
                write_json(prepared / "pauses.json", _read(origin.directory / "pauses.json"))
                manifest = {
                    "name": name, "experiment_sha256": sha256(prepared / "experiment.json"),
                    "development_definition_sha256": original_digest,
                    "development_freeze_sha256": sha256(origin.directory / "freeze.json"),
                    "first_success": success["run"], "test_layouts": layouts,
                }
                if layout_data is not None:
                    write_json(prepared / "layouts.json", layout_data)
                    manifest["layout_data_sha256"] = sha256(prepared / "layouts.json")
                write_json(prepared / "batch.json", manifest)
                prepared.rename(directory)
        return cls(origin, name)

    def test_ready(self):
        return self.origin.test_ready()

    def _verify_freeze(self, definition, *, definition_digest=None):
        manifest = _read(self.directory / "batch.json")
        original = self.origin.directory / "experiment.json"
        origin_definition = _read(original)
        frozen, sources = self.origin._verify_freeze(origin_definition)
        if (manifest["name"] != self.name
                or manifest["development_freeze_sha256"] != sha256(self.origin.directory / "freeze.json")
                or manifest["development_definition_sha256"] != frozen["definition_sha256"]
                or manifest["first_success"] != frozen["first_success"]):
            raise ValueError("The formal batch's original development freeze changed")
        origin_definition["spec"]["test_layouts"] = manifest["test_layouts"]
        digest = definition_digest or sha256(self.directory / "experiment.json")
        if (definition != origin_definition or digest != manifest["experiment_sha256"]
                or any(row["definition_sha256"] != digest for row in self._episodes(phase="test"))):
            raise ValueError("Formal batch layouts or experiment conditions changed")
        if "layout_data_sha256" in manifest:
            self._read_layout_data(manifest)
        return frozen, sources

    def _read_layout_data(self, manifest):
        raw = (self.directory / "layouts.json").read_bytes()
        if hashlib.sha256(raw).hexdigest() != manifest["layout_data_sha256"]:
            raise ValueError("Formal batch layout data changed")
        return json.loads(raw)

    def layout_data(self):
        return self._read_layout_data(_read(self.directory / "batch.json"))

    def verify(self):
        """Check the original evidence, frozen conditions and this batch's declaration."""
        self.test_ready()
        definition = _read(self.directory / "experiment.json")
        self._verify_freeze(definition)
        return definition

    def check_layout(self, layout):
        definition = self.verify()
        if layout not in definition["spec"]["test_layouts"]:
            raise ValueError(f"Undeclared formal layout in {self.name}: {layout}")
        return definition

    def run(self, phase, layout_id, **options):
        if phase != "test":
            raise ValueError("A formal batch accepts test episodes only")
        return super().run(phase, layout_id, **options)

    def episodes(self):
        return self.origin._episodes(phase="development") + super().episodes()

    def summary(self, detail=False, *, episodes=None):
        summary = super().summary(detail, episodes=self.episodes() if episodes is None else episodes)
        summary.update(test_batch=self.name, development_experiment=str(self.origin.directory))
        return summary

    def report(self, task_id, label):
        episodes = self.episodes()
        summary = self.summary(detail=True, episodes=episodes)
        write_json(self.directory / "summary.json", summary)
        layouts = ("layouts.json",) if (self.directory / "layouts.json").is_file() else ()
        write_task_report(self, task_id=task_id, label=label, summary=summary, episodes=episodes,
                          evidence=("batch.json", *layouts, "experiment.json", "summary.json",
                                    "episodes/test/", "../../freeze.json", "../../episodes/development/"))
        return summary
