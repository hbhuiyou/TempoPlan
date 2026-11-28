"""Base preflight, qualification and experiment lifecycle for Open Door."""
import json
from pathlib import Path
from zoneinfo import ZoneInfo

from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec
from robot_base.io import write_json
from robot_base.motion import MotionContract
from robot_base.preflight import inspect_platform
from robot_base.qualification import calibrate, verify_qualification
from robot_base.records import is_scored, is_successful
from robot_base.report import write_task_report
from tasks.open_door.protocol import DEVELOPMENT, PLAN, SPEC, VIEWS

ROOT = Path(__file__).resolve().parents[2]
CONTRACT = MotionContract(precise_position_m=.004)


def _controller(platform, tool):
    return ContinuousController(platform, tool, gripper=platform, contract=CONTRACT)


def _summarize(experiment):
    episodes = experiment.episodes()
    summary = experiment.summary(detail=True, episodes=episodes)
    write_json(experiment.directory / "summary.json", summary)
    write_task_report(experiment, task_id="level3_open_door", label="LabUtopia Level-3 Open Door",
                      summary=summary, episodes=episodes, tz=ZoneInfo("Asia/Shanghai"))


def run_phase(platform, args):
    output = args.output
    identity = platform.identity()
    deadline = SPEC["original_deadline_s"]
    if args.phase in {"inspect", "calibrate"}:
        platform.prepare_calibration()
        tool = platform.tool_transform()
        arm = _controller(platform, tool)
        preflight = inspect_platform(platform, arm, layout_id=args.layout,
                                     directory=output / "preflight", views=VIEWS,
                                     declared_deadline_s=deadline)
        write_json(output / "preflight.json", preflight)
        if args.phase == "inspect":
            return
        for layout in DEVELOPMENT[1:]:
            inspection = inspect_platform(platform, arm, layout_id=layout,
                                          directory=output / layout, views=VIEWS,
                                          declared_deadline_s=deadline)
            write_json(output / layout / "preflight.json", inspection)
        platform.prepare_calibration()
        write_json(output / "tool.json", tool)
        certificate = calibrate(
            output / "qualification", arm, platform, identity, gripper=True,
            translation_world_m=[0., 0., .01], rotation_vector_world_rad=[0., 0., .05],
            speed_m_s=.05, angular_speed_rad_s=.30,
            position_tolerance_m=.005, orientation_tolerance_rad=.03,
        )
        verify_qualification(certificate, arm, identity, require_gripper=True)
        print("OPEN_DOOR_CALIBRATION_OK", flush=True)
        return

    from tasks.open_door.policy import OpenDoorPolicy

    tool_path = (args.calibration / "tool.json").resolve()
    arm = _controller(platform, json.loads(tool_path.read_text()))
    if args.experiment.exists():
        experiment = Experiment(args.experiment, ROOT)
    elif args.phase == "development":
        sources = [ROOT / path for path in PLAN["source_files"]]
        sources.extend(ROOT.glob("tasks/open_door/*.py"))
        sources.extend(ROOT.glob("robot_base/*.py"))
        sources.append(tool_path)
        experiment = Experiment.create(args.experiment, ROOT, ExperimentSpec(**SPEC),
                                       source_files=sources,
                                       qualification=args.calibration / "qualification/qualification.json")
    else:
        raise ValueError("A frozen experiment is required for formal testing")

    try:
        if args.phase == "development":
            policy = OpenDoorPolicy()
            episode = experiment.run("development", args.layout, arm=arm, platform=platform,
                                     identity=identity, policy=policy, review=policy.review)
            write_json(output / "episode.json", episode)
            print("OPEN_DOOR_DEVELOPMENT", episode.get("reason"), episode.get("score"), flush=True)
        else:
            reference = next(row["run"] for row in experiment.episodes()
                             if row["phase"] == "development" and is_successful(row))
            for layout in SPEC["test_layouts"]:
                attempts = [row for row in experiment.episodes()
                            if row["phase"] == "test" and row["layout_id"] == layout]
                if any(is_scored(row) for row in attempts):
                    continue
                remaining = 1 + SPEC["max_unscored_retries"] - len(attempts)
                for _ in range(remaining):
                    policy = OpenDoorPolicy(reference=reference)
                    episode = experiment.run("test", layout, arm=arm, platform=platform,
                                             identity=identity, policy=policy, review=policy.review)
                    print("OPEN_DOOR_TEST", layout, episode.get("reason"), episode.get("score"), flush=True)
                    _summarize(experiment)
                    if is_scored(episode):
                        break
    finally:
        _summarize(experiment)
