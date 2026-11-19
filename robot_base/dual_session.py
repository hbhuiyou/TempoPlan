"""Two arm controllers over one observation stream and simulation clock."""
from .session import RobotSession


class DualRobotSession(RobotSession):
    """Select an arm for each command while the adapter holds the other arm."""

    def __init__(self, arms, observer, *, allow_gripper, max_grasp_attempts=2,
                 deadline_sim_s=None, record=None):
        if len(arms) != 2 or arms.keys() != allow_gripper.keys():
            raise ValueError("Declare two distinct arms and both gripper permissions")
        primary = next(iter(arms))
        super().__init__(arms[primary], observer, record=record)
        self._arms = {
            name: RobotSession(
                arm, observer, allow_gripper=allow_gripper[name], record=self._arm_record(name),
                max_grasp_attempts=max_grasp_attempts, deadline_sim_s=deadline_sim_s,
            )
            for name, arm in arms.items()
        }

    def _arm_record(self, name):
        def record(event):
            self._emit({**event, "arm": name})
        return record

    def _pose(self):
        return {
            name: {
                **session._pose(),
                "gripper_opening": list(session._arm.adapter.read_state().gripper_opening),
            }
            for name, session in self._arms.items()
        }

    def capabilities(self):
        return {
            "arms": {name: session.capabilities() for name, session in self._arms.items()},
            "camera_views": list(self._observer.camera_views),
            "execution": "one_arm_at_a_time_shared_clock",
        }

    def observe(self, views=()):
        observation = super().observe(views)
        observation["arms"] = observation.pop("tcp_pose")
        return observation

    def execute(self, action, *, arm, measurement_id):
        return self.execute_plan([action], arm=arm, measurement_id=measurement_id)[0]

    def execute_plan(self, actions, *, arm, measurement_id):
        if self._closed or self.action_failed:
            raise RuntimeError("This episode cannot execute further actions")
        if arm not in self._arms:
            raise ValueError(f"Unknown arm: {arm}")
        timestamp = self._time()
        if not self._measurement or (measurement_id, timestamp) != self._measurement:
            raise ValueError("A current, unused measurement_id is required for either arm")
        session = self._arms[arm]
        session._measurement = self._measurement
        try:
            reports = session.execute_plan(actions, measurement_id=measurement_id)
            self._measurement = None
            return [{**report, "arm": arm} for report in reports]
        finally:
            session._measurement = None
            self.action_failed = session.action_failed
            if self.action_failed:
                self._measurement = None

    def close(self):
        super().close()
        for session in self._arms.values():
            session.close()
