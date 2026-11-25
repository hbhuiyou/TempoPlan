"""Two named arm controllers sharing one observation stream and clock."""
from .records import ENDPOINT_RETRY_REQUIRED
from .session import RobotSession


class DualRobotSession(RobotSession):
    """Execute one arm's plan while the scene adapter holds the other arm."""

    def __init__(self, arms, observer, *, allow_gripper, deadline_sim_s=None, record=None):
        if (len(arms) != 2 or arms.keys() != allow_gripper.keys() or
                any(not isinstance(name, str) or not name.strip() for name in arms)):
            raise ValueError("Declare two named arms and both gripper permissions")
        controllers = tuple(arms.values())
        if controllers[0].adapter is controllers[1].adapter:
            raise ValueError("Each arm needs its own arm adapter")
        super().__init__(controllers[0], observer, deadline_sim_s=deadline_sim_s, record=record)
        self._arms = {
            name: RobotSession(
                controller, observer, allow_gripper=allow_gripper[name],
                deadline_sim_s=deadline_sim_s,
                record=self._arm_record(name),
            )
            for name, controller in arms.items()
        }

    def _arm_record(self, name):
        def record(event):
            self._emit({**event, "arm": name})
        return record

    def _emit(self, event):
        if event["event"] == "observation":
            event["arms"] = event.pop("tcp_pose")
        super()._emit(event)

    def _pose(self):
        poses = {}
        for name, session in self._arms.items():
            state = session._arm.adapter.read_state()
            position, orientation = session._arm.tcp_pose_from_state(state)
            poses[name] = {
                "position_world_m": position,
                "quaternion_wxyz": orientation,
                "gripper_opening": list(state.gripper_opening),
            }
        return poses

    def capabilities(self):
        return {
            "arms": {name: session.capabilities() for name, session in self._arms.items()},
            "camera_views": list(self._observer.camera_views),
            "execution": "one_arm_at_a_time_shared_clock",
        }

    @property
    def grasp_attempts(self):
        return sum(session.grasp_attempts for session in self._arms.values())

    @property
    def endpoint_retry_pending(self):
        return self.retry_pending == ENDPOINT_RETRY_REQUIRED

    @property
    def retry_pending(self):
        return next((session.retry_pending for session in self._arms.values() if session.retry_pending), None)

    @property
    def retry_arm(self):
        return next((name for name, session in self._arms.items() if session.retry_pending), None)

    @property
    def endpoint_retry_arm(self):
        return self.retry_arm if self.endpoint_retry_pending else None

    def observe(self, views=()):
        observation = super().observe(views)
        observation["arms"] = observation.pop("tcp_pose")
        return observation

    def execute(self, action, *, arm, measurement_id):
        return self.execute_plan([action], arm=arm, measurement_id=measurement_id)[0]

    def execute_plan(self, actions, *, arm, measurement_id, retry_endpoint=False, retry_tracking=False):
        if self._closed or self.action_failed:
            raise RuntimeError("This episode cannot execute further actions")
        if arm not in self._arms:
            raise ValueError(f"Unknown arm: {arm}")
        if (measurement_id, self._time()) != self._measurement:
            raise ValueError("A current, unused measurement_id is required for either arm")
        session = self._arms[arm]
        if self.retry_pending and not session.retry_pending:
            raise ValueError("Complete TCP recovery on the same arm")
        session._measurement = self._measurement
        try:
            reports = session.execute_plan(actions, measurement_id=measurement_id)
            return [{**report, "arm": arm} for report in reports]
        finally:
            if session._measurement is None:
                self._measurement = None
            session._measurement = None
            self.action_failed = session.action_failed

    def close(self):
        super().close()
        for session in self._arms.values():
            session.close()
