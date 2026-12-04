"""Develop and test a small RGB-D target task with a local mock simulator."""
import argparse
import json
from pathlib import Path

import numpy as np

from robot_base.adapter import ArmState
from robot_base.agent_channel import AgentPolicy, exchange_files
from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.io import json_default, write_json
from robot_base.perception import point_from_pixel
from robot_base.preflight import check_task_deadline, inspect_platform
from robot_base.qualification import calibrate, verify_qualification
from robot_base.records import TCP_RETRY_STATUSES
from robot_base.report import write_task_report
from robot_base.session import Action


ROOT = Path(__file__).resolve().parents[1]
LAYOUTS = {"practice": .115, "test_near": .121, "test_far": .13}
VIEWS = ("inspection",)
TOOL = {"position_m": [0., 0., 0.], "quaternion_wxyz": [1., 0., 0., 0.]}
IDENTITY = {
    "platform": "Base mock simulator", "robot": "mock Cartesian arm", "adapter_revision": "1",
    "configuration": {"dt": .02, "tool": TOOL},
}
GOAL_VERDICT = "target_verified"
INCOMPLETE_VERDICT = "target_unverified"
GREEN = bytes((0, 255, 0))
RED = bytes((255, 0, 0))


class MockPlatform:
    """Ideal position tracking and a synthetic status pixel, without contact physics."""

    dt = IDENTITY["configuration"]["dt"]
    camera_views = VIEWS

    def task_deadline_s(self, layout_id):
        if layout_id not in LAYOUTS:
            raise ValueError(f"Unknown task layout {layout_id}")
        return 2.

    def reset(self, layout_id, episode_directory):
        self.target_z = None if layout_id == "empty" else LAYOUTS[layout_id]
        self.directory = episode_directory
        self.position = np.array([0., 0., .1])
        self.attitude = [1., 0., 0., 0.]
        self.steps = self.frames = 0

    def read_state(self):
        return ArmState(self.position.copy(), self.attitude, 0.)

    def step(self, command):
        self.position = np.asarray(command.ee_position_world_m)
        self.attitude = command.ee_quaternion_wxyz
        self.steps += 1

    def stop_motion(self):
        pass

    def sim_time_s(self):
        return self.steps * self.dt

    def capture(self, views):
        if not views:
            return {}
        self.frames += 1
        rgb = self.directory / f"frame_{self.frames:03d}.ppm"
        depth = rgb.with_name(rgb.stem + "_depth.npy")
        color = GREEN if abs(self.position[2] - self.target_z) < .001 else RED
        rgb.write_bytes(b"P6\n1 1\n255\n" + color)
        np.save(depth, np.array([[self.target_z]]), allow_pickle=False)
        return {VIEWS[0]: {"rgb": str(rgb), "depth_m": str(depth),
                           "K": [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
                           "position_world_m": [0., 0., 0.],
                           "quat_world_from_optical_wxyz": [1., 0., 0., 0.]}}

    def evaluate(self):
        passed = bool(np.linalg.norm(self.position - [0., 0., self.target_z]) < .001)
        return {"passed": passed, "reason": "TCP reached target" if passed else "TCP outside target"}


def demo_policy(session):
    session.capabilities()
    colors = (RED,)
    while True:
        observation = session.observe(VIEWS)
        rgb = Path(observation["cameras"][VIEWS[0]]["rgb"])
        if not rgb.read_bytes().endswith(colors):
            raise ValueError("Expected a target marker in the mock observation")
        target = point_from_pixel(observation, VIEWS[0], [0, 0])
        report = session.execute(Action("move_tcp_pose", {
            "position_world_m": target["point_world_m"],
            "quaternion_wxyz": observation["tcp_pose"]["quaternion_wxyz"],
            "speed_m_s": .06, "motion_context": "empty",
        }), measurement_id=target["measurement_id"])
        if report["status"] not in TCP_RETRY_STATUSES:
            return
        colors = (RED, GREEN)


def demo_review(observe):
    # The mock renderer encodes the state so this fixture can read its own RGB output.
    rgb = observe(VIEWS)["cameras"][VIEWS[0]]["rgb"]
    verdict = GOAL_VERDICT if Path(rgb).read_bytes().endswith(GREEN) else INCOMPLETE_VERDICT
    return VisualReview(verdict, (rgb,), "independent")


def inspect(platform, arm, directory):
    report = inspect_platform(platform, arm, layout_id="practice", directory=directory, views=VIEWS)
    write_json(directory / "inspection.json", report)
    return report


def calibrate_demo(platform, arm, directory):
    platform.reset("empty", directory)
    certificate = calibrate(
        directory, arm, platform, IDENTITY, translation_world_m=[0., 0., .01],
        rotation_vector_world_rad=[0., 0., .05], speed_m_s=.06, angular_speed_rad_s=.3,
        position_tolerance_m=.001, orientation_tolerance_rad=.01,
    )
    verify_qualification(certificate, arm, IDENTITY)
    return {"qualification": certificate}


def open_experiment(directory, platform, *, interactive, agent_timeout_s, create):
    run = directory / "run"
    if run.exists() or not create:
        return Experiment(run, ROOT)
    deadline = check_task_deadline(platform, "practice")
    spec = ExperimentSpec(
        ("practice",), ("test_near", "test_far"), deadline, GOAL_VERDICT,
        {"task": "reach the marker", "model": "external agent" if interactive else "demo fixture",
         "agent_timeout_s": agent_timeout_s if interactive else None},
        test_review_source="self_reviewed" if interactive else "independent",
    )
    return Experiment.create(run, ROOT, spec,
                             source_files=[Path(__file__), *(ROOT / "robot_base").glob("*.py")],
                             qualification=directory / "calibration" / "qualification.json")


def run_layout(experiment, platform, arm, phase, layout):
    spec = json.loads((experiment.directory / "experiment.json").read_text(encoding="utf-8"))["spec"]
    timeout_s = spec["condition"]["agent_timeout_s"]
    policy, review = demo_policy, demo_review
    if timeout_s is not None:
        def exchange(name, request):
            channel = platform.directory / "agent"
            print(f"Waiting for {channel / (name + '.response.json')}", flush=True)
            return exchange_files(channel, name, request, timeout_s=timeout_s)

        policy = AgentPolicy(exchange, VIEWS)
        review = policy.review
    return experiment.run(phase, layout, arm=arm, platform=platform, identity=IDENTITY,
                          policy=policy, review=review)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("demo", "inspect", "calibrate", "development", "test", "status"))
    parser.add_argument("layout", nargs="?")
    parser.add_argument("--directory", type=Path, required=True, help="A local output directory within the project")
    parser.add_argument("--interactive", action="store_true", help="Use an external agent when creating a development run")
    parser.add_argument("--agent-timeout-s", type=float, default=300., help="Wall-clock reply limit when creating an interactive run")
    args = parser.parse_args(argv)
    directory = args.directory.resolve()
    if not directory.is_relative_to(ROOT) or directory == ROOT:
        parser.error("Select a dedicated output directory inside the project")
    if args.interactive and args.phase != "development":
        parser.error("Select --interactive when starting development")
    if args.interactive and (not np.isfinite(args.agent_timeout_s) or args.agent_timeout_s <= 0):
        parser.error("Set a positive agent response wall-clock timeout")
    if args.phase == "test" and args.layout not in ("test_near", "test_far"):
        parser.error("Select the declared layout test_near or test_far")
    if args.layout is not None and (args.phase not in {"development", "test"} or
                                    (args.phase == "development" and args.layout != "practice")):
        parser.error("A layout is accepted for development (practice) or test")
    if args.phase == "demo" and directory.exists() and any(directory.iterdir()):
        parser.error("Use a new or empty directory for the end-to-end demonstration")

    platform = MockPlatform()
    arm = ContinuousController(platform, TOOL)
    if args.phase == "inspect":
        return inspect(platform, arm, directory / "inspection")
    if args.phase == "calibrate":
        return calibrate_demo(platform, arm, directory / "calibration")
    if args.phase == "demo":
        inspect(platform, arm, directory / "inspection")
        calibrate_demo(platform, arm, directory / "calibration")
    experiment = open_experiment(directory, platform, interactive=args.interactive,
                                 agent_timeout_s=args.agent_timeout_s,
                                 create=args.phase in {"demo", "development"})
    if args.phase == "demo":
        developed = run_layout(experiment, platform, arm, "development", "practice")
        if not developed.get("score", {}).get("success_within_original_deadline"):
            raise RuntimeError(f"Mock development did not reach first success: {developed['run']}")
        for layout in ("test_near", "test_far"):
            run_layout(experiment, platform, arm, "test", layout)
        episodes = experiment.episodes()
        summary = experiment.summary(episodes=episodes)
        write_json(experiment.directory / "summary.json", summary)
        write_task_report(experiment, task_id="minimal_task", label="Minimal example task",
                          summary=summary, episodes=episodes)
        if summary["successes"] != summary["planned_tests"]:
            raise RuntimeError(f"Mock test did not pass every layout: {experiment.directory / 'summary.json'}")
        return summary
    elif args.phase in {"development", "test"}:
        return run_layout(experiment, platform, arm, args.phase, args.layout or "practice")
    return experiment.summary()


if __name__ == "__main__":
    print(json.dumps(main(), indent=2, ensure_ascii=False, default=json_default))
