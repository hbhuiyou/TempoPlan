"""Engine-neutral test doubles and adapter contract checks for platform branches."""
import numpy as np

from .adapter import ArmState, InfrastructureError, MotionLimitError


class SimulatedPlatform:
    """In-process fake adapter: ideal tracking, synthetic RGB-D and a fixed clock."""

    camera_views = ("inspection",)
    supports_joint_posture = True

    def __init__(self, dt=1 / 60):
        self.dt = dt
        self.infrastructure_failures = set()
        self.layout_ids = []
        self.directory = None
        self.reset_state()

    def reset_state(self):
        self.position = np.zeros(3)
        self.quaternion = [1., 0., 0., 0.]
        self.opening = 1.
        self.ticks = 0
        self.commands = []
        self.frames = 0
        self.stop_called = False
        self.limit_x = None

    def reset(self, layout_id, directory):
        self.layout_ids.append(layout_id)
        if layout_id in self.infrastructure_failures:
            self.infrastructure_failures.remove(layout_id)
            raise InfrastructureError("simulator failed to initialize")
        self.reset_state()
        self.directory = directory

    def sim_time_s(self):
        return self.dt * self.ticks

    def read_state(self):
        return ArmState(self.position.copy(), self.quaternion, 0., [self.opening])

    def step(self, command):
        if self.limit_x is not None and command.ee_position_world_m[0] > self.limit_x:
            raise MotionLimitError("workspace limit")
        self.commands.append(command)
        self.position = np.asarray(command.ee_position_world_m)
        self.quaternion = command.ee_quaternion_wxyz
        self.ticks += 1

    def stop_motion(self):
        self.stop_called = True

    def set_gripper(self, *, closed):
        self.opening = 0. if closed else 1.
        self.ticks += 1

    def capture(self, views):
        pixel = np.zeros((5, 5, 3), dtype=np.uint8)
        if self.directory is not None:
            path = self.directory / f"frame_{self.frames:03d}.ppm"
            path.write_bytes(b"P6\n5 5\n255\n" + pixel.tobytes())
            pixel = path
            self.frames += 1
        return {name: {"rgb": pixel, "depth_m": np.ones((5, 5)),
                       "K": [[2, 0, 2], [0, 2, 2], [0, 0, 1]],
                       "position_world_m": [0., 0., 0.],
                       "quat_world_from_optical_wxyz": [1., 0., 0., 0.]}
                for name in views}

    def read_contacts(self):
        return [{"sensor": "tool", "force_world_n": [0., 0., 1.]}]

    def apply_force(self, command):
        self.force_command = command
        self.ticks += 1

    def evaluate(self):
        return {"passed": True, "reason": "synthetic evaluator"}


class DeadlineSimulatedPlatform(SimulatedPlatform):
    """Simulated platform that also publishes the platform task deadline."""

    def __init__(self, deadline_s=1., **kwargs):
        super().__init__(**kwargs)
        self.deadline_s = float(deadline_s)

    def task_deadline_s(self, layout_id):
        return self.deadline_s


def check_adapter_contract(case, platform, *, layout_id, directory, views):
    """Assert the engine-neutral parts of the EpisodeAdapter contract.

    Platform branches call this from their own tests; physics, rendering and
    step size stay engine-specific and are not asserted here.
    """
    case.assertTrue(getattr(platform, "camera_views", ()), "declare camera_views")
    platform.reset(layout_id, directory)
    case.assertEqual(platform.sim_time_s(), 0., "reset must start a new clock")
    frame = platform.capture(views)
    for view in views:
        case.assertIn(view, frame)
        for key in ("rgb", "depth_m", "K", "position_world_m", "quat_world_from_optical_wxyz"):
            case.assertIn(key, frame[view])
    evaluation = platform.evaluate()
    case.assertIs(type(evaluation.get("passed")), bool)
    case.assertIsInstance(evaluation.get("reason"), str)
    case.assertEqual(platform.sim_time_s(), 0., "capture and evaluate must not advance the clock")
    deadline = platform.task_deadline_s(layout_id)
    case.assertIsInstance(deadline, float)
    case.assertGreater(deadline, 0.)
