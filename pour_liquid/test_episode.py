"""Run one held-out Level-2 Pour Liquid episode from the frozen recipe."""
import argparse
import json
import os
from pathlib import Path
import sys
import traceback


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--layout", required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--casebook", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    repo = Path(os.environ.get("LABUTOPIA_REPO", "/root/LabUtopia")).resolve()
    sys.path.insert(0, str(repo))
    from importlib import import_module
    for namespace in ("utils", "tasks", "factories", "robots"):
        import_module(namespace)
    from isaacsim import SimulationApp

    app = SimulationApp({
        "headless": True, "sync_loads": False, "limit_cpu_threads": 8,
        "disable_viewport_updates": True,
        "extra_args": [
            "--/physics/cooking/ujitsoCollisionCooking=false",
            "--/physics/cooking/ujitsoRemoteCacheEnabled=false",
            "--/rtx/raytracing/fractionalCutoutOpacity=true",
            "--/app/renderer/skipMaterialLoading=true",
        ],
    })
    try:
        from pour_liquid.experiment import controller
        from pour_liquid.platform import LAYOUTS, PourPlatform
        from pour_liquid.policy import configure_case_memory, policy, review
        from robot_base.io import write_json
        from robot_base.experiment import Experiment

        definition = json.loads((args.experiment / "experiment.json").read_text())
        if args.layout not in definition["spec"]["test_layouts"]:
            raise ValueError(f"Undeclared formal test layout: {args.layout}")
        expected_seed = definition["spec"]["condition"]["layout_seeds"].get(args.layout)
        if expected_seed != args.seed:
            raise ValueError(f"Seed mismatch for {args.layout}: {args.seed} != {expected_seed}")
        LAYOUTS[args.layout] = args.seed
        casebook = json.loads(args.casebook.read_text())
        configure_case_memory(casebook, args.output / "decision_trace.json")
        platform = PourPlatform(repo)
        qualification = Path(definition["qualification"])
        tool = json.loads((Path.cwd() / qualification.parent.parent / "tool.json").read_text())
        arm = controller(platform, tool)
        experiment = Experiment(args.experiment, Path.cwd())
        episode = experiment.run("test", args.layout, arm=arm, platform=platform,
                                 identity=platform.identity(), policy=policy, review=review)
        write_json(args.output / "episode.json", episode)
        trace_path = args.output / "decision_trace.json"
        if trace_path.is_file():
            trace = json.loads(trace_path.read_text())
            trace["episode_case_ids"] = casebook.get("test_case_ids", [])
            trace["reference_mode"] = casebook.get("reference_mode")
            write_json(trace_path, trace)
        write_json(args.experiment / "summary.json", experiment.summary())
        print(f"POUR_TEST {args.layout} seed={args.seed} native={episode.get('evaluator', {}).get('passed')} "
              f"status={episode.get('status')} reason={episode.get('reason')}", flush=True)
    except Exception:
        (args.output / "error.txt").write_text(traceback.format_exc())
        traceback.print_exc()
        os._exit(1)
    app.close()


if __name__ == "__main__":
    main()
