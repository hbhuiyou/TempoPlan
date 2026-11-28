"""Run calibration, Open Door development or a frozen formal batch."""
import argparse
import faulthandler
import os
from pathlib import Path
import traceback

from platform_adapter import load_labutopia
from tasks.open_door.protocol import DEVELOPMENT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("calibrate", "inspect", "development", "test"))
    parser.add_argument("--experiment", type=Path)
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--layout", default=DEVELOPMENT[0])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.phase in {"development", "test"} and (args.experiment is None or args.calibration is None):
        parser.error("Development and test require --experiment and --calibration")
    if args.phase == "test":
        from robot_base.experiment import Experiment
        Experiment(args.experiment, Path(__file__).resolve().parents[2]).test_ready()

    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    repo = Path(os.environ.get("LABUTOPIA_REPO", "/root/LabUtopia")).resolve()
    load_labutopia(repo)
    faulthandler.dump_traceback_later(90, repeat=True)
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
        from platform_adapter.open_door import OpenDoorPlatform
        from tasks.open_door.experiment import run_phase
        run_phase(OpenDoorPlatform(repo), args)
    except Exception:
        (args.output / "error.txt").write_text(traceback.format_exc())
        traceback.print_exc()
        os._exit(1)
    faulthandler.cancel_dump_traceback_later()
    app.close()


if __name__ == "__main__":
    main()
