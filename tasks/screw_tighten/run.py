"""Develop and evaluate AutoBio's original screw-tighten task."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.geometry import rotation
from robot_base.io import sha256, write_json
from robot_base.motion import MotionContract
from robot_base.qualification import calibrate, verify_qualification
from robot_base.session import Action
from tasks.workflow import check_close_commands, open_frozen, report

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / "results/base_autobio/screw_tighten"
ARM_NAMES = ("cap_arm", "tube_arm")
VERDICT = "cap_on_tube_released_withdrawn_stable"
TOOL = dict(position_m=[.013, 0., -.0004], quaternion_wxyz=[1., 0., 0., 0.])
MODULES = ("move_tcp_pose", "move_relative", "rotate_relative", "open_gripper", "close_gripper", "hold")
TABLE_VIEWS = ("table_cam_front", "table_cam_left")
CLOSE_LIMIT = 6


def receive(path, observation):
    while not path.exists():
        time.sleep(.05)
    message = json.loads(path.read_text(encoding="utf-8"))
    paths = {camera["rgb"] for camera in observation["cameras"].values()}
    images = message.get("viewed_images", [])
    if (message.get("measurement_id") != observation["measurement_id"] or not images
            or not set(images) <= paths or not str(message.get("reason", "")).strip()):
        raise ValueError("Supply the current measurement ID, reviewed image paths and decision rationale")
    return message


class ScrewTightenPolicy:
    def __init__(self, platform):
        self.platform = platform

    @property
    def channel(self):
        return self.platform.directory / "decisions"

    def __call__(self, session):
        capabilities = session.capabilities()
        write_json(self.channel / "capabilities.json", capabilities)
        write_json(self.channel / "instruction.json", dict(instruction=self.platform.task.task_info["prefix"]))
        views = TABLE_VIEWS
        close_commands = dict.fromkeys(ARM_NAMES, 0)
        index = 0
        while True:
            observation = session.observe(views)
            write_json(self.channel / f"observation_{index:03d}.json", observation)
            print(f"WAITING {index} sim={observation['sim_time_s']:.3f} {self.channel}", flush=True)
            decision = receive(self.channel / f"decision_{index:03d}.json", observation)
            if decision.get("finish"):
                return
            views = tuple(decision.get("next_views", TABLE_VIEWS))
            if not views or len(views) != len(set(views)) or not set(views) <= set(capabilities["camera_views"]):
                raise ValueError("Select one or more distinct declared camera views")
            actions = [Action(row["name"], row.get("parameters", {})) for row in decision["actions"]]
            if any(action.name not in MODULES for action in actions):
                raise ValueError("Action is outside the declared control modules")
            arm = decision["arm"]
            check_close_commands(actions, close_commands[arm], CLOSE_LIMIT)
            results = session.execute_plan(actions, arm=arm,
                                           measurement_id=observation["measurement_id"])
            close_commands[arm] += sum(row["action"] == "close_gripper" for row in results)
            write_json(self.channel / f"result_{index:03d}.json", results)
            print([(row["arm"], row["action"], row["success"], row["stop_reason"]) for row in results],
                  flush=True)
            if session.action_failed:
                return
            index += 1

    def review(self, observe):
        observation = observe(TABLE_VIEWS)
        write_json(self.channel / "review_observation.json", observation)
        print(f"WAITING REVIEW {self.channel}", flush=True)
        decision = receive(self.channel / "review.json", observation)
        verdict = decision["verdict"]
        if verdict not in {VERDICT, "goal_not_verified"}:
            raise ValueError("Use one of the declared visual verdicts")
        return VisualReview(verdict, tuple(decision["viewed_images"]), "self_reviewed")


def source_files():
    return sorted(str(path.relative_to(ROOT)) for path in (ROOT / "robot_base").glob("*.py")) + [
        "platform_adapter/autobio.py", "platform_adapter/autobio_dual.py",
        "platform_adapter/autobio_screw_tighten.py",
        "tasks/screw_tighten/run.py", "tasks/screw_tighten/PROMPT.md", "tasks/workflow.py",
        "AGENTS.md", "docs/AUTOBIO.md",
    ]


def hardware_identity(platform):
    from platform_adapter.autobio_dual import AUTOBIO, mujoco

    with TemporaryDirectory() as temp:
        binary = Path(temp) / "model.mjb"
        mujoco.mj_saveModel(platform.model, str(binary), None)
        physics = sha256(binary)
    files = ["screw_tighten.py", "task.py", "libmjlab.so.3.3.0"]
    configuration = {
        "compiled_model_sha256": physics,
        "mujoco_version": mujoco.__version__,
        **{name: sha256(AUTOBIO / name) for name in files},
        **{name: sha256(ROOT / name)
           for name in ("platform_adapter/autobio.py", "platform_adapter/autobio_dual.py",
                        "platform_adapter/autobio_screw_tighten.py")},
    }
    return {
        name: dict(platform="AutoBio", robot=f"Aloha VX300s {adapter.arm.prefix}",
                   adapter_revision="autobio_dual_v1", configuration=configuration)
        for name, adapter in platform.arms.items()
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["inspect", "calibrate", "development", "freeze", "test", "status", "reconcile"])
    parser.add_argument("layout", nargs="?")
    parser.add_argument("--directory", type=Path, default=RESULTS)
    parser.add_argument("--test-count", type=int, default=100)
    parser.add_argument("--test-seed-start", type=int, default=200)
    parser.add_argument("--master-seed", type=int,
                        help="Generate independent episode seeds with numpy.random.default_rng(master_seed)")
    parser.add_argument("--model", default="Codex GPT-6")
    parser.add_argument("--interrupted-phase", choices=["development", "test"])
    parser.add_argument("--reason")
    args = parser.parse_args(argv)
    directory = args.directory.resolve()
    if not directory.is_relative_to(ROOT):
        parser.error("Use a results directory inside the project")
    if args.test_count < 1 or args.test_seed_start < 20:
        parser.error("Test count must be positive and test seeds must start at 20 or above")
    run = directory / "run"
    if args.phase in {"status", "reconcile", "freeze"}:
        experiment = Experiment(run, ROOT)
        if args.phase == "reconcile":
            if not all((args.layout, args.interrupted_phase, args.reason)):
                parser.error("Specify layout, interrupted phase and the interruption reason")
            experiment.record_interruption(args.interrupted_phase, args.layout, args.reason)
        if args.phase == "freeze":
            experiment.freeze()
        print(json.dumps(report(experiment, "screw_tighten", "AutoBio 双臂拧紧离心管盖"),
                         ensure_ascii=False, indent=2))
        return

    layout = args.layout or ("dev_0" if args.phase != "test" else f"test_{args.test_seed_start}")
    experiment = open_frozen(run, ROOT, layout) if args.phase == "test" else None
    from platform_adapter.autobio_screw_tighten import ScrewTightenAdapter

    wall_start = time.time()
    platform = ScrewTightenAdapter(ARM_NAMES)
    try:
        contract = MotionContract(precise_position_m=.0012, precise_angle_rad=.015,
                                  endpoint_position_limit_m=.008)
        arms = {name: ContinuousController(adapter, TOOL, gripper=adapter, contract=contract)
                for name, adapter in platform.arms.items()}
        if args.phase == "inspect":
            platform.reset(layout, directory / "inspection")
            frames = platform.capture(platform.camera_views)
            write_json(platform.directory / "frames.json", frames)
            print(json.dumps(frames, indent=2))
            return
        identities = hardware_identity(platform)
        qualifications = {name: directory / "calibration" / name / "qualification.json" for name in arms}
        if args.phase == "calibrate":
            for name, arm in arms.items():
                platform.reset("cal_0", directory / "calibration_images" / name)
                platform.capture(("table_cam_front", "table_cam_left"))
                _, attitude = arm.read_tcp_pose()
                path = calibrate(
                    qualifications[name].parent, arm, platform, identities[name],
                    translation_world_m=[0, 0, .01],
                    rotation_vector_world_rad=(rotation(attitude)[:, 0] * .05).tolist(),
                    speed_m_s=.05, angular_speed_rad_s=.3, position_tolerance_m=.005,
                    orientation_tolerance_rad=.03, gripper=True,
                )
                verify_qualification(path, arm, identities[name], require_gripper=True)
                print(path, flush=True)
            write_json(directory / "calibration" / "wall.json",
                       dict(started_epoch=wall_start, finished_epoch=time.time()))
            return
        if args.master_seed is None:
            test_seeds = list(range(args.test_seed_start, args.test_seed_start + args.test_count))
            seed_protocol = dict(generator="sequential_episode_seeds", start=args.test_seed_start,
                                 episodes=args.test_count)
        else:
            import numpy as np
            test_seeds = np.random.default_rng(args.master_seed).integers(
                0, 2**32 - 1, size=args.test_count).tolist()
            if len(set(test_seeds)) != len(test_seeds):
                parser.error("Master seed generated duplicate episode seeds")
            seed_protocol = dict(generator="numpy.random.default_rng", master_seed=args.master_seed,
                                 episode_seed_range="[0, 2**32 - 1)", episodes=args.test_count,
                                 seeds_in_order=test_seeds)
        spec = ExperimentSpec(
            development_layouts=tuple(f"dev_{index}" for index in range(20)),
            test_layouts=tuple(f"test_{seed}" for seed in test_seeds),
            original_deadline_s=platform.task_deadline_s(layout),
            required_verdict=VERDICT, require_gripper=True,
            max_unscored_retries=1, test_review_source="self_reviewed",
            condition=dict(
                task="Screw on centrifuge tube cap", platform="AutoBio dual Aloha VX300s", model=args.model,
                prompt_revision="screw_tighten/PROMPT.md", prompt_sha256=sha256(ROOT / "tasks/screw_tighten/PROMPT.md"),
                max_close_commands_per_arm=CLOSE_LIMIT,
                evaluator_revision=identities["cap_arm"]["configuration"]["screw_tighten.py"],
                case_reference=dict(mode="frozen_reference", decision_priority="90/10",
                                    success_role="primary_judgment", failure_role="risk_review_and_refinement"),
                allowed_control_modules=MODULES,
                online_parameter_rules="Current reviewed RGB-D, measured arm state, public tool and prop dimensions. "
                                       "Specify arm, sequence, poses, velocities and settling duration.",
                episode_seed_protocol=seed_protocol,
            ),
        )
        if experiment is None:
            experiment = Experiment(run, ROOT) if run.exists() else Experiment.create(
                run, ROOT, spec, source_files=source_files(), qualification=qualifications)
        policy = ScrewTightenPolicy(platform)
        try:
            episode = experiment.run(args.phase, layout, arm=arms, identity=identities, platform=platform,
                                     policy=policy, review=policy.review)
            print(json.dumps(episode.get("score", episode.get("reason")), ensure_ascii=False), flush=True)
        finally:
            report(experiment, "screw_tighten", "AutoBio 双臂拧紧离心管盖")
    finally:
        platform.close()


if __name__ == "__main__":
    main()
