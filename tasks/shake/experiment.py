"""Base experiment lifecycle for the LabUtopia Shake task."""
import json
from pathlib import Path

from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec
from robot_base.io import write_json
from robot_base.motion import MotionContract
from robot_base.preflight import inspect_platform
from robot_base.qualification import calibrate, verify_qualification
from robot_base.report import write_task_report

from tasks.shake.policy import policy, review
from tasks.shake.protocol import DEVELOPMENT, HELD_OUT, LAYOUTS, PLAN, PLAN_PATH

ROOT = Path(__file__).resolve().parents[2]


def run_phase(platform, args, output):
    identity = platform.identity()
    if args.phase == "calibrate":
        platform.prepare_calibration()
        tool = platform.tool_transform()
        arm = ContinuousController(platform, tool, gripper=platform, contract=MotionContract(precise_position_m=.004))
        preflight = inspect_platform(platform, arm, layout_id=DEVELOPMENT[0],
                                     directory=output / "preflight", views=("overhead", "camera_1"))
        write_json(output / "preflight.json", preflight)
        platform.evaluation_state = None
        write_json(output / "tool.json", tool)
        certificate = calibrate(
            output / "qualification", arm, platform, identity,
            translation_world_m=[0, 0, .01], rotation_vector_world_rad=[0, 0, .05],
            speed_m_s=.05, angular_speed_rad_s=.30,
            position_tolerance_m=.005, orientation_tolerance_rad=.03, gripper=True,
        )
        verify_qualification(certificate, arm, identity, require_gripper=True)
        print("SHAKE_CALIBRATION_OK", flush=True)
        return

    if not args.experiment or not args.qualification or not args.tool:
        raise ValueError("Development and test require --experiment, --qualification and --tool")
    tool = json.loads(args.tool.read_text())
    arm = ContinuousController(platform, tool, gripper=platform, contract=MotionContract(precise_position_m=.004))
    if args.experiment.exists():
        experiment = Experiment(args.experiment, ROOT)
    else:
        if args.phase != "development":
            raise ValueError("Formal testing requires an existing frozen experiment")
        deadline = platform.task_deadline_s(DEVELOPMENT[0])
        spec = ExperimentSpec(
            development_layouts=DEVELOPMENT, test_layouts=HELD_OUT,
            original_deadline_s=deadline,
            required_verdict=PLAN["task"]["required_visual_verdict"], require_gripper=True,
            max_unscored_retries=0, test_review_source=PLAN["report"]["visual_review_source"],
            condition={
                "task": "LabUtopia Level-1 Shake", "model": "Deterministic RGB-D policy",
                "native_evaluator": identity["configuration"]["evaluation_sha256"],
                "layout_seeds": LAYOUTS,
                "case_reference": PLAN["case_reference"],
                "max_grasp_attempts": PLAN["budgets"]["max_grasp_attempts"],
                "allowed_control_modules": PLAN["freeze"]["allowed_control_modules"],
                "online_parameter_rules": PLAN["freeze"]["online_parameter_rules"],
            },
        )
        sources = [ROOT / "tasks/__init__.py", ROOT / "tasks/endpoint.py",
                   *ROOT.glob("tasks/shake/*.py"), ROOT / "tasks/shake/run.sh", PLAN_PATH,
                   ROOT / "platform_adapter/__init__.py", ROOT / "platform_adapter/shake.py",
                   *ROOT.glob("robot_base/*.py"), args.tool.resolve()]
        experiment = Experiment.create(args.experiment, ROOT, spec, source_files=sources,
                                       qualification=args.qualification)
    layout_id = args.layout or (DEVELOPMENT[0] if args.phase == "development" else None)
    episode = experiment.run(args.phase, layout_id, arm=arm, platform=platform,
                             identity=identity, policy=policy, review=review)
    write_json(output / "episode.json", episode)
    episodes = experiment.episodes()
    summary = experiment.summary(episodes=episodes)
    write_json(args.experiment / "summary.json", summary)
    write_task_report(experiment, task_id="shake", label="LabUtopia Level-1 Shake",
                      summary=summary, episodes=episodes)
    print(f"SHAKE_EPISODE {args.phase} {layout_id} {episode.get('score')} {episode.get('reason')}", flush=True)
