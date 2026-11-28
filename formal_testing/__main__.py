"""Declare and run LabUtopia layouts using a verified development freeze."""

import argparse
import json
from pathlib import Path
import sys
from tempfile import mkdtemp
from unittest.mock import patch

from formal_testing import FormalBatch
from robot_base.experiment import Experiment, _read
from robot_base.io import sha256, write_json
from robot_base.records import is_scored


ROOT = Path(__file__).resolve().parents[1]
TASKS = {"shake": "LabUtopia Level-1 Shake", "pour_liquid": "LabUtopia Level-2 Pour Liquid",
         "open_door": "LabUtopia Level-3 Open Door"}


def declare(origin, name, layout_file):
    spec = _read(origin.directory / "experiment.json")["spec"]
    seeds = _read(layout_file)
    if not isinstance(seeds, dict) or any(type(seed) is not int or not 0 <= seed < 2**32
                                         for seed in seeds.values()):
        raise ValueError("Use a JSON object mapping each layout ID to an unsigned 32-bit seed")
    if "layout_seeds" in spec["condition"]:
        development = {spec["condition"]["layout_seeds"][layout]
                       for layout in spec["development_layouts"]}
    else:
        development = {spec["condition"]["layouts"][layout][1]
                       for layout in spec["development_layouts"]}
    if len(set(seeds.values())) != len(seeds) or development.intersection(seeds.values()):
        raise ValueError("Use distinct formal seeds outside the development layouts")
    return FormalBatch.declare(origin, name, seeds, layout_data=seeds)


def _run_shake(batch, layout, seed, definition, output, tool):
    from tasks.shake import experiment, protocol, run

    qualification = batch.root / definition["qualification"]
    tool = batch.origin._inside(batch.root, tool or qualification.parent.parent / "tool.json")
    if tool.relative_to(batch.root).as_posix() not in definition["source_files"]:
        raise ValueError("Select the original frozen Shake tool file with --tool")
    # The frozen CLI checks the original success before it loads the simulator.
    def run_phase(platform, args, directory):
        args.experiment = batch.directory
        return run_phase_original(platform, args, directory)

    run_phase_original = experiment.run_phase
    argv = ["shake", "test", "--experiment", str(batch.origin.directory), "--layout", layout,
            "--qualification", str(qualification), "--tool", str(tool), "--output", str(output)]
    with (patch.object(sys, "argv", argv), patch.dict(protocol.LAYOUTS, {layout: seed}),
          patch.object(experiment, "Experiment", return_value=batch),
          patch.object(experiment, "run_phase", run_phase)):
        run.main()


def _pour_casebook(batch):
    from tasks.pour_liquid.case_memory import build_casebook, episode_case, load_development_cases

    development = load_development_cases(batch.origin.directory)
    traces = {}
    for path in (batch.directory / "launches").glob("*/output/episode.json"):
        trace = path.with_name("decision_trace.json")
        if trace.is_file():
            traces[_read(path)["run"]] = _read(trace).get("parameters", {})
    scored = sorted((episode for episode in batch._episodes(phase="test") if is_scored(episode)),
                    key=lambda episode: episode["finished_epoch"])
    prior = []
    for episode in scored:
        run = episode["run"]
        case = episode_case(f"test:{episode['layout_id']}", episode, traces.get(run))
        case["episode_sha256"] = sha256(batch.directory / run / "episode.json")
        prior.append(case)
    return build_casebook(development, prior)


def _run_pour(batch, layout, seed, definition, output):
    from tasks.pour_liquid import test_batch, test_episode

    casebook = output.with_name("casebook.json")
    write_json(casebook, _pour_casebook(batch))
    # The frozen worker reads the seed from its supplied definition in memory.
    spec = definition["spec"]
    definition = {**definition, "spec": {**spec, "condition": {**spec["condition"],
                                                             "layout_seeds": batch.layout_data()}}}
    argv = ["pour_liquid", "--experiment", str(batch.directory), "--layout", layout, "--seed", str(seed),
            "--casebook", str(casebook), "--output", str(output)]
    with (patch.object(sys, "argv", argv),
          patch.object(test_batch, "verify_experiment", return_value=(batch, definition))):
        test_episode.main()


def _run_open_door(batch, layout, seed, definition, output):
    from tasks.open_door import experiment, protocol, run

    index = definition["spec"]["test_layouts"].index(layout)
    native_object = index % 3
    material = seed % 5
    layout_values = [native_object, seed, material]
    qualification = batch.root / definition["qualification"]
    calibration = qualification.parent.parent
    original_run_phase = experiment.run_phase

    def run_one(platform, args):
        args.experiment = batch.directory
        saved_layouts = {layout: layout_values}
        saved_tests = protocol.SPEC["test_layouts"]
        try:
            protocol.LAYOUTS.clear()
            protocol.LAYOUTS.update(saved_layouts)
            protocol.SPEC["test_layouts"] = [layout]
            return original_run_phase(platform, args)
        finally:
            protocol.SPEC["test_layouts"] = saved_tests

    argv = ["open_door", "test", "--experiment", str(batch.origin.directory),
            "--calibration", str(calibration), "--layout", layout, "--output", str(output)]
    import robot_base.experiment as experiment_base

    with (patch.object(sys, "argv", argv),
          patch.object(protocol, "LAYOUTS", {layout: layout_values}),
          patch.object(experiment_base, "Experiment", return_value=batch),
          patch.object(experiment, "Experiment", return_value=batch),
          patch.object(experiment, "run_phase", run_one)):
        run.main()


def run(batch, task, layout, tool=None):
    with batch.origin._lock():
        definition = batch.check_layout(layout)
        seed = batch.layout_data()[layout]
        launches = batch.directory / "launches"
        launches.mkdir(exist_ok=True)
        output = Path(mkdtemp(prefix="episode-", dir=launches)) / "output"
        if task == "shake":
            _run_shake(batch, layout, seed, definition, output, tool)
        elif task == "pour_liquid":
            _run_pour(batch, layout, seed, definition, output)
        else:
            _run_open_door(batch, layout, seed, definition, output)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("declare", "test", "status", "reconcile"))
    parser.add_argument("batch")
    parser.add_argument("--task", choices=TASKS, required=True)
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--layout-file", type=Path)
    parser.add_argument("--layout")
    parser.add_argument("--tool", type=Path, help="Original tool file for Shake if it used a custom path")
    parser.add_argument("--reason")
    args = parser.parse_args(argv)
    if args.operation == "declare" and args.layout_file is None:
        parser.error("Specify --layout-file when declaring a batch")
    if args.operation in {"test", "reconcile"} and not args.layout:
        parser.error("Specify --layout")
    if args.operation == "reconcile" and not args.reason:
        parser.error("Specify the interruption --reason")

    origin = Experiment(args.experiment, ROOT)
    origin.test_ready()
    sources = _read(origin.directory / "freeze.json")["sources"]
    if f"tasks/{args.task}/policy.py" not in sources:
        raise ValueError("The development freeze belongs to a different LabUtopia task")
    batch = (declare(origin, args.batch, args.layout_file) if args.operation == "declare"
             else FormalBatch(origin, args.batch))
    if args.operation == "test":
        run(batch, args.task, args.layout, args.tool)
    elif args.operation == "reconcile":
        batch.check_layout(args.layout)
        batch.record_interruption("test", args.layout, args.reason)
    else:
        batch.verify()
    print(json.dumps(batch.report(args.task, TASKS[args.task]), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
