"""Declare and run independent AutoBio test seeds with an existing development freeze."""

import argparse
from contextlib import contextmanager
from importlib import import_module
import json
from pathlib import Path
import re
import runpy
import sys

from formal_testing import FormalBatch
from robot_base.experiment import Experiment, _read


ROOT = Path(__file__).resolve().parents[1]
TASKS = {
    "thermal_open": "AutoBio thermal cycler opening",
    "transfer_tube": "AutoBio centrifuge tube transfer",
    "screw_tighten": "AutoBio dual-arm centrifuge tube cap tightening",
}


def _seed(value):
    if isinstance(value, str) and re.fullmatch(r"test_[0-9]+", value):
        value = int(value[5:])
    if type(value) is not int or not 0 <= value < 2**32:
        raise ValueError(f"Expected an AutoBio episode seed or test_<seed>: {value!r}")
    return value


def _layouts(args, origin):
    if args.seed_file is not None:
        values = _read(args.seed_file)
        if isinstance(values, dict):
            values = values.get("seeds", values.get("test_layouts"))
        if not isinstance(values, list):
            raise ValueError("The seed file must contain a list of seeds or test layout IDs")
    elif args.seed_start is not None:
        values = range(args.seed_start, args.seed_start + args.test_count)
    else:
        import numpy as np

        values = np.random.default_rng(args.master_seed).integers(0, 2**32 - 1, size=args.test_count).tolist()
    seeds = [_seed(value) for value in values]
    definition = _read(origin.directory / "experiment.json")
    development = {int(name.rsplit("_", 1)[-1]) for name in definition["spec"]["development_layouts"]}
    overlap = sorted(set(seeds) & development)
    if overlap:
        raise ValueError(f"Formal seeds overlap the development seeds: {overlap}")
    return [f"test_{seed}" for seed in seeds]


def _report(batch, task_id, label):
    return batch.report(task_id, label)


@contextmanager
def _batch_entry(module, opener):
    saved_open, saved_report = module.open_frozen, module.report
    module.open_frozen, module.report = opener, _report
    try:
        yield
    finally:
        module.open_frozen, module.report = saved_open, saved_report


def run_frozen_task(batch, task, layout):
    """Supply only the batch opener and report writer to the original frozen task CLI."""
    batch.check_layout(layout)
    name = f"tasks.{task}.run"
    policy_module = _read(batch.origin.directory / "freeze.json")["policy"]["module"]
    task_args = ["test", layout, "--directory", str(batch.origin.directory.parent)]

    def opener(directory, root, selected):
        if (Path(directory).resolve() != batch.origin.directory or Path(root).resolve() != batch.root
                or selected != layout):
            raise ValueError("The frozen task opened a different experiment or layout")
        return batch

    if policy_module == name:
        module = import_module(name)
        with _batch_entry(module, opener):
            module.main(task_args)
    elif policy_module == "__main__":
        workflow = import_module("tasks.workflow")
        argv = sys.argv
        try:
            sys.argv = [name, *task_args]
            with _batch_entry(workflow, opener):
                runpy.run_module(name, run_name="__main__", alter_sys=True)
        finally:
            sys.argv = argv
    else:
        raise ValueError(f"Unexpected frozen policy module for {task}: {policy_module}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("declare", "test", "status", "reconcile"))
    parser.add_argument("batch")
    parser.add_argument("--task", required=True, choices=TASKS)
    parser.add_argument("--directory", required=True, type=Path)
    parser.add_argument("--layout")
    parser.add_argument("--reason")
    seeds = parser.add_mutually_exclusive_group()
    seeds.add_argument("--seed-file", type=Path)
    seeds.add_argument("--seed-start", type=int)
    seeds.add_argument("--master-seed", type=int)
    parser.add_argument("--test-count", type=int, default=100)
    args = parser.parse_args(argv)
    directory = args.directory.resolve()
    if not directory.is_relative_to(ROOT):
        parser.error("Use an original AutoBio experiment directory inside the project")
    if args.operation == "declare":
        if all(value is None for value in (args.seed_file, args.seed_start, args.master_seed)):
            parser.error("Declare --seed-file, --seed-start or --master-seed")
        if args.test_count < 1:
            parser.error("Declare a positive test count")
    elif args.operation in {"test", "reconcile"} and not args.layout:
        parser.error("Specify the declared --layout")
    if args.operation == "reconcile" and not args.reason:
        parser.error("Specify the interruption --reason")

    origin = Experiment(directory / "run", ROOT)
    origin.test_ready()
    sources = _read(origin.directory / "freeze.json")["sources"]
    if f"tasks/{args.task}/run.py" not in sources:
        raise ValueError("The development freeze belongs to a different task or release entry point")
    if args.operation == "declare":
        batch = FormalBatch.declare(origin, args.batch, _layouts(args, origin))
    else:
        batch = FormalBatch(origin, args.batch)
        batch.verify()
    if args.operation == "test":
        run_frozen_task(batch, args.task, args.layout)
        return
    if args.operation == "reconcile":
        batch.check_layout(args.layout)
        batch.record_interruption("test", args.layout, args.reason)
    print(json.dumps(_report(batch, args.task, TASKS[args.task]), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
