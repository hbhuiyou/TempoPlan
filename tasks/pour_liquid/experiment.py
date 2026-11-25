"""Use Base's qualification, episode recording and freeze lifecycle."""
import json
import hashlib
from pathlib import Path

from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec
from robot_base.io import write_json
from robot_base.motion import MotionContract
from robot_base.preflight import inspect_platform
from robot_base.qualification import calibrate, verify_qualification
from robot_base.report import write_task_report

from platform_adapter.pour_liquid import LAYOUTS, VIEWS

ROOT = Path(__file__).resolve().parents[2]
DEVELOPMENT = "dev_00"
VERDICT = "upright_source_held_near_receiver"
MASTER_SEED = 42
TEST_LAYOUTS = tuple(f"test_{index:02d}" for index in range(30))


def test_seed(layout_id):
    value = f"LabUtopia-Level2-PourLiquid:{MASTER_SEED}:{layout_id}".encode("utf-8")
    return int(hashlib.sha256(value).hexdigest()[:8], 16)


def controller(platform, tool):
    return ContinuousController(platform, tool, gripper=platform, contract=MotionContract(
        precise_position_m=.004, tracking_position_m=.022, tracking_angle_rad=.09,
    ))


def run(platform, args):
    identity = platform.identity()
    write_json(args.output / "platform.json", identity)
    if args.phase == "calibrate":
        platform.prepare_calibration()
        tool = platform.tool_transform()
        arm = controller(platform, tool)
        preflight = inspect_platform(platform, arm, layout_id=DEVELOPMENT,
                                     directory=args.output / "preflight", views=VIEWS)
        write_json(args.output / "preflight.json", preflight)
        platform.evaluation_state = None
        write_json(args.output / "tool.json", tool)
        certificate = calibrate(
            args.output / "qualification", arm, platform, identity,
            translation_world_m=[0, 0, .01], rotation_vector_world_rad=[.047, .017, 0],
            speed_m_s=.05, angular_speed_rad_s=.30,
            position_tolerance_m=.006, orientation_tolerance_rad=.03, gripper=True,
        )
        verify_qualification(certificate, arm, identity, require_gripper=True)
        print("POUR_CALIBRATION_OK", flush=True)
        return

    from tasks.pour_liquid.policy import policy, review

    calibration = args.calibration
    tool_path = calibration / "tool.json"
    arm = controller(platform, json.loads(tool_path.read_text()))
    deadline = platform.task_deadline_s(DEVELOPMENT)
    spec = ExperimentSpec(
        development_layouts=(DEVELOPMENT,), test_layouts=TEST_LAYOUTS,
        original_deadline_s=deadline,
        required_verdict=VERDICT, require_gripper=True,
        max_unscored_retries=0, test_review_source="self_reviewed",
        condition={
            "task": "LabUtopia Level-2 Pour Liquid",
            "model": "zero-shot RGB-D geometry with rolling 90/10 case references",
            "phase": "rolling case-based formal evaluation",
            "native_evaluator": "PickPourTaskController._check_phase_success",
            "platform": identity,
            "layout_seeds": {"dev_00": LAYOUTS[DEVELOPMENT],
                             **{layout_id: test_seed(layout_id) for layout_id in TEST_LAYOUTS}},
            "test_seed_protocol": {
                "master_seed": MASTER_SEED, "count": len(TEST_LAYOUTS),
                "derivation": "uint32(first 8 hex digits of SHA256('LabUtopia-Level2-PourLiquid:<master_seed>:<layout_id>'))",
                "judgment": "native evaluator",
            },
            "case_reference": {"mode": "rolling_completed", "decision_priority": "90/10",
                               "success_role": "primary_judgment", "failure_role": "risk_review_and_refinement"},
            "max_grasp_attempts": 1,
            "allowed_control_modules": ["move_tcp_pose", "open_gripper", "close_gripper", "hold"],
            "online_parameter_rules": {
                "positions": "Read both beaker rims and current TCP from synchronized RGB-D.",
                "success_reference": "Reuse the action structure and parameter values from the latest confirmed success; recompute all coordinates from current RGB-D.",
                "failure_reference": "If a prior native failure reached pouring without completing tilt, increase tilt by 2 degrees, capped at 84 degrees; always check lift evidence before transfer.",
                "tilt_range_deg": [78, 84],
            },
            "case_scope": {
                "initial_reference": "this experiment's own development episodes and recorded first success",
                "rolling_reference": "completed cases from this formal test batch only",
                "excluded": "test attempts from any other batch",
            },
        },
    )
    if args.experiment.exists():
        experiment = Experiment(args.experiment, ROOT)
    else:
        sources = [ROOT / "tasks/__init__.py", ROOT / "tasks/endpoint.py",
                   *ROOT.glob("tasks/pour_liquid/*.py"), ROOT / "tasks/pour_liquid/run.sh",
                   ROOT / "platform_adapter/__init__.py", ROOT / "platform_adapter/pour_liquid.py",
                   ROOT / "platform_adapter/shake.py", ROOT / "tasks/shake/__init__.py", ROOT / "tasks/shake/protocol.py",
                   ROOT / "tasks/shake/experiment.plan.json", ROOT / "tasks/shake/vision.py",
                   *ROOT.glob("robot_base/*.py"), tool_path.resolve()]
        experiment = Experiment.create(args.experiment, ROOT, spec, source_files=sources,
                                       qualification=calibration / "qualification/qualification.json")
    episode = experiment.run("development", DEVELOPMENT, arm=arm, platform=platform,
                             identity=identity, policy=policy, review=review)
    write_json(args.output / "episode.json", episode)
    episodes = experiment.episodes()
    summary = experiment.summary(episodes=episodes)
    write_json(args.experiment / "summary.json", summary)
    write_task_report(experiment, task_id="pour_liquid", label="LabUtopia Level-2 Pour Liquid",
                      summary=summary, episodes=episodes)
    print(f"POUR_EPISODE {episode.get('score')} {episode.get('reason')}", flush=True)
