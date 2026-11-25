"""Launch a development episode or calibrate the LabUtopia Level-2 Pour Liquid task."""
import argparse
from importlib import import_module
import os
from pathlib import Path
import sys
import traceback


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("calibrate", "development"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--experiment", type=Path)
    parser.add_argument("--calibration", type=Path)
    args = parser.parse_args()
    if args.phase == "development" and (args.experiment is None or args.calibration is None):
        parser.error("Development requires --experiment and --calibration")
    args.output.mkdir(parents=True, exist_ok=False)
    repo = Path(os.environ.get("LABUTOPIA_REPO", "/root/LabUtopia")).resolve()
    sys.path.insert(0, str(repo))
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
        from task.pour_liquid.experiment import run
        from task.pour_liquid.platform import PourPlatform
        run(PourPlatform(repo), args)
    except Exception:
        (args.output / "error.txt").write_text(traceback.format_exc())
        traceback.print_exc()
        os._exit(1)
    app.close()


if __name__ == "__main__":
    main()
