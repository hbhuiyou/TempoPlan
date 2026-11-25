"""Launch the Level-1 Shake experiment in Isaac Sim."""
import argparse
import faulthandler
from pathlib import Path
import os
import sys
import traceback



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["inspect", "calibrate", "development", "test"])
    parser.add_argument("--experiment", type=Path)
    parser.add_argument("--qualification", type=Path)
    parser.add_argument("--layout")
    parser.add_argument("--tool", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.phase == "test":
        if args.experiment is None:
            parser.error("Formal testing requires --experiment")
        from robot_base.records import require_success
        require_success(args.experiment)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    repo = Path(os.environ.get("LABUTOPIA_REPO", "/root/LabUtopia")).resolve()
    # Import the upstream namespace packages before Kit adds a conflicting utils package.
    sys.path.insert(0, str(repo))
    import importlib
    for package in ("utils", "tasks", "factories", "robots"):
        importlib.import_module(package)

    faulthandler.dump_traceback_later(100, repeat=True)
    from task.shake.protocol import PLAN
    from isaacsim import SimulationApp
    app = SimulationApp({
        "headless": True, "sync_loads": False, "limit_cpu_threads": 8,
        "disable_viewport_updates": True,
        "extra_args": ["--/physics/cooking/ujitsoCollisionCooking=false",
                       "--/physics/cooking/ujitsoRemoteCacheEnabled=false",
                       "--/rtx/raytracing/fractionalCutoutOpacity=true",
                       "--/app/renderer/skipMaterialLoading=" +
                       str(PLAN["platform"]["render_configuration"]["skip_material_loading"]).lower()],
    })
    try:
        from task.shake.platform import ShakePlatform
        platform = ShakePlatform(repo)
        if args.phase == "inspect":
            platform.inspect(output)
        else:
            from task.shake.experiment import run_phase
            run_phase(platform, args, output)
    except Exception:
        (output / "error.txt").write_text(traceback.format_exc())
        traceback.print_exc()
        os._exit(1)
    faulthandler.cancel_dump_traceback_later()
    app.close()


if __name__ == "__main__":
    main()
