"""Declare and run Pipette layouts using a verified development freeze."""

import argparse
import json
import math
from pathlib import Path
import time

from formal_testing import FormalBatch
from platform_adapter.cap.equipment import ROOT, inside
from robot_base import records
from robot_base.experiment import Experiment, _read
from robot_base.io import json_default, sha256, write_json
from tasks import experiment as study


class PipetteOrigin(Experiment):
    """Read a Pipette first success using its study-level source snapshot."""

    @property
    def study_directory(self):
        return self.directory.parent

    def test_ready(self):
        return study.verify_success(self, _read(self.study_directory / "prepared.json"))

    def _verify_freeze(self, definition, *, definition_digest=None):
        manifest = _read(self.study_directory / "prepared.json")
        frozen = _read(self.directory / "freeze.json")
        sources = manifest["sources"]
        if ({key: definition[key] for key in ("spec", "qualification")}
                != manifest["definitions"][self.directory.name]
                or frozen["sources"] != sources
                or frozen["definition_sha256"] != (definition_digest or sha256(self.directory / "experiment.json"))):
            raise ValueError("Frozen Pipette experiment conditions changed")
        for name, digest in sources.items():
            if (sha256(self._inside(self.root, name)) != digest
                    or sha256(self._inside(self.study_directory / "source_snapshot", name)) != digest):
                raise ValueError(f"Prepared source changed: {name}")
        return frozen, sources


def _offsets(row):
    offsets = row["group_offsets"]
    if (not isinstance(offsets, dict) or any(
            not isinstance(vector, list) or len(vector) != 3
            or any(type(value) not in (int, float) or not math.isfinite(value) for value in vector)
            for vector in offsets.values())):
        raise ValueError("Pipette group offsets must map group names to finite XYZ vectors")
    return tuple(sorted((name, tuple(vector)) for name, vector in offsets.items()))


def declare(origin, name, layouts):
    task = origin.directory.name
    success = origin.test_ready()
    development = _read(Path(success["episode"]).parent / "private/layout.json")
    rows = [row for row in layouts["placements"] if row["task"] == task and row["split"] == "test"]
    rows = json.loads(json.dumps(rows, default=json_default, allow_nan=False))
    offsets = [_offsets(row) for row in rows]
    if len(set(offsets)) != len(rows) or _offsets(development) in offsets:
        raise ValueError("Use distinct formal scene offsets outside the development layout")
    return FormalBatch.declare(origin, name, [row["id"] for row in rows],
                               layout_data={"placements": rows, "generator": layouts.get("generator"),
                                            "seed": layouts.get("seed")})


def _source_manifest(batch, definition, condition, layout, gpu, sources):
    deadline = definition["spec"]["original_deadline_s"]
    return {
        "task": condition["task"], "layout": layout, "split": "test",
        "backend": condition["backend"], "robot": condition["robot"], "seed": condition["seed"],
        "motion_policy": condition["legacy_motion_policy"] or condition["tcp_motion_policy"],
        "budget_sim_s": deadline, "original_timeout_sim_s": deadline, "recovery_budget_sim_s": deadline,
        "max_attempts": condition["max_grasp_attempts"], "files": sources,
        "source_snapshot": str(batch.origin.study_directory / "source_snapshot"),
        "layouts_sha256": sha256(batch.directory / "layouts.json"), "model": condition["model"], "gpu": gpu,
    }


def run(batch, layout):
    with batch._lock():
        definition = batch.check_layout(layout)
        spec, definition_file = definition["spec"], batch.directory / "experiment.json"
        condition, deadline = spec["condition"], spec["original_deadline_s"]
        existing = batch._episodes(phase="test")
        if any(row["status"] == "running" for row in existing):
            raise ValueError("Reconcile the interrupted episode before starting another")
        previous = [row for row in existing if row["layout_id"] == layout]
        if any(row["evaluation_started"] for row in previous):
            raise ValueError("This formal layout already started evaluation")
        if len(previous) > spec["max_unscored_retries"]:
            raise ValueError("Formal layout exhausted its declared unscored retries")

        sources = _read(batch.origin.directory / "freeze.json")["sources"]
        gpu = study.gpu_preflight(batch.directory)
        attempt = f"episodes/test/{layout}/attempt_{len(previous):03d}"
        folder = batch.directory / attempt
        folder.mkdir(parents=True)
        started = time.monotonic()
        episode = dict(schema_version=records.RECORD_SCHEMA_VERSION, run=attempt, phase="test",
                       status="running", layout_id=layout, evaluation_started=False,
                       started_epoch=time.time(), definition_sha256=sha256(definition_file),
                       source_hashes=sources, policy=condition, gpu=gpu)
        episode_path = folder / "episode.json"
        write_json(episode_path, episode)

        def on_running():
            episode.update(evaluation_started=True, evaluation_started_epoch=time.time())
            write_json(episode_path, episode)

        try:
            write_json(folder / "source_manifest.json",
                       _source_manifest(batch, definition, condition, layout, gpu, sources))
            study.launch(folder, batch.directory / "layouts.json", condition, layout, deadline,
                         definition["qualification"], on_running)
            try:
                study.archive_depths(folder)
                archived = study.archive_episode(folder, condition["task"], deadline)
                batch.verify()
                episode.update(archived)
            except (OSError, ValueError, KeyError) as exc:
                episode.update(status="infrastructure_error", failure_category="evidence_archive", reason=str(exc))
                raise
        except (Exception, KeyboardInterrupt) as exc:
            if episode["status"] == "running":
                category = "interrupted" if episode["evaluation_started"] else "infrastructure_before_start"
                episode.update(status="infrastructure_error", failure_category=category, reason=str(exc))
            raise
        finally:
            episode.update(finished_epoch=time.time(), wall_s=time.monotonic() - started)
            write_json(episode_path, episode)
            batch.report(condition["task"], condition["label"])
        return episode


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("declare", "test", "status", "reconcile"))
    parser.add_argument("batch")
    parser.add_argument("--task", choices=study.TASK_IDS, required=True)
    parser.add_argument("--study", type=Path, default=study.DEFAULT_STUDY)
    parser.add_argument("--layout")
    parser.add_argument("--reason")
    layout_source = parser.add_mutually_exclusive_group()
    layout_source.add_argument("--layout-file", type=Path)
    layout_source.add_argument("--seed", type=int)
    parser.add_argument("--test-count", type=int, default=study.TEST_COUNT)
    args = parser.parse_args(argv)
    if args.operation == "declare":
        if args.layout_file is None and args.seed is None:
            parser.error("Specify --layout-file or --seed")
        if args.test_count < 1:
            parser.error("Declare a positive test count")
    elif args.operation in {"test", "reconcile"} and not args.layout:
        parser.error("Specify --layout")
    if args.operation == "reconcile" and not args.reason:
        parser.error("Specify the interruption --reason")

    origin = PipetteOrigin(inside(args.study / args.task), ROOT)
    origin.test_ready()
    if args.operation == "declare":
        layouts = (_read(args.layout_file) if args.layout_file is not None
                   else study.make_layouts(seed=args.seed, count=args.test_count))
        batch = declare(origin, args.batch, layouts)
    else:
        batch = FormalBatch(origin, args.batch)
    if args.operation == "test":
        print(json.dumps(run(batch, args.layout)["score"], ensure_ascii=False, indent=2))
        return
    if args.operation == "reconcile":
        batch.check_layout(args.layout)
        batch.record_interruption("test", args.layout, args.reason)
    definition = batch.verify()
    print(json.dumps(batch.report(args.task, definition["spec"]["condition"]["label"]),
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
