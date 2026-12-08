"""Run Open Door with live image-based decisions from the Coding Agent."""

import argparse
from dataclasses import replace
from hashlib import sha256
import json
import math
import os
from pathlib import Path

from platform_adapter import load_labutopia
from robot_base.agent_channel import AgentPolicy, exchange_files
from robot_base.experiment import Experiment, ExperimentSpec
from tasks.open_door.experiment import ROOT, _controller, _summarize
from tasks.open_door.protocol import DEVELOPMENT, LAYOUTS, PLAN, SPEC, VIEWS


PROMPT = Path(__file__).with_name("PROMPT.md")


def _create_experiment(directory, calibration, timeout_s):
    layouts = {layout: LAYOUTS[layout] for layout in DEVELOPMENT}
    formal = [f"seed42_{index:02d}" for index in range(30)]
    for index, layout in enumerate(formal):
        seed = int.from_bytes(sha256(f"LabUtopia-Level3-OpenDoor:42:{layout}".encode()).digest()[:4], "big")
        layouts[layout] = [index % 3, seed, seed % 5]
    spec = replace(ExperimentSpec(**SPEC), test_layouts=formal, condition={
        **SPEC["condition"], "layouts": layouts, "model": "Interactive Coding Agent",
        "prompt_revision": PROMPT.relative_to(ROOT).as_posix(),
        "agent_reply_timeout_s": timeout_s, "master_seed": 42,
    }, policy_config={"agent_reply_timeout_s": timeout_s, "views": VIEWS})
    sources = [*PLAN["source_files"], Path(__file__), PROMPT, calibration / "tool.json",
               *Path(__file__).parent.glob("*.py"), *ROOT.glob("robot_base/*.py")]
    return Experiment.create(directory, ROOT, spec, source_files=sources,
                             qualification=calibration / "qualification/qualification.json")


def _run_layout(experiment, phase, layout, spec, calibration):
    from isaacsim import SimulationApp

    # Use the same simulator configuration as the original Open Door entry point.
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
        from platform_adapter.open_door import OpenDoorPlatform

        platform = OpenDoorPlatform(Path(os.environ.get("LABUTOPIA_REPO", "/root/LabUtopia")).resolve())
        arm = _controller(platform, json.loads((calibration / "tool.json").read_text()))
        timeout_s = spec["condition"]["agent_reply_timeout_s"]
        reference = experiment.test_ready()["run"] if phase == "test" else None
        prompt = PROMPT.read_text(encoding="utf-8")

        def exchange(name, request):
            channel = platform.directory / "agent"
            print(f"AGENT_REQUEST {channel / (name + '.request.json')}", flush=True)
            return exchange_files(channel, name, {**request, "layout_id": layout,
                                                   "successful_reference": reference, "prompt": prompt},
                                  timeout_s=timeout_s)

        policy = AgentPolicy(exchange, VIEWS)
        try:
            return experiment.run(phase, layout, arm=arm, platform=platform, identity=platform.identity(),
                                  policy=policy, review=policy.review)
        finally:
            _summarize(experiment)
    finally:
        app.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("development", "test"))
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, help="Existing qualification, required for a new experiment")
    parser.add_argument("--layout", required=True)
    parser.add_argument("--agent-timeout-s", type=float, default=300., help="Reply time limit for a new experiment")
    args = parser.parse_args()
    directory = args.experiment.resolve()
    if not directory.is_relative_to(ROOT) or directory == ROOT:
        parser.error("Select a dedicated experiment directory inside the project")
    if args.phase == "development" and args.layout not in DEVELOPMENT:
        parser.error("Select a declared development layout")
    if directory.exists():
        experiment = Experiment(directory, ROOT)
    else:
        if args.phase != "development" or args.calibration is None:
            parser.error("Start a new experiment in development with --calibration")
        if not math.isfinite(args.agent_timeout_s) or args.agent_timeout_s <= 0:
            parser.error("Set a positive finite agent reply timeout")
        experiment = _create_experiment(directory, args.calibration.resolve(), args.agent_timeout_s)
    definition = json.loads((directory / "experiment.json").read_text())
    spec = definition["spec"]
    if spec["condition"].get("prompt_revision") != PROMPT.relative_to(ROOT).as_posix():
        parser.error("Select an interactive Open Door experiment")
    if args.phase == "test":
        experiment.test_ready()
        if args.layout not in spec["test_layouts"]:
            parser.error("Select a declared seed42 layout")
    calibration = (ROOT / definition["qualification"]).parent.parent
    LAYOUTS.update(spec["condition"]["layouts"])
    load_labutopia(Path(os.environ.get("LABUTOPIA_REPO", "/root/LabUtopia")).resolve())
    episode = _run_layout(experiment, args.phase, args.layout, spec, calibration)
    print("OPEN_DOOR_AGENT", episode.get("reason"), episode.get("score"), flush=True)


if __name__ == "__main__":
    main()
