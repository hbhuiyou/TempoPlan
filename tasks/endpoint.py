"""Resume a LabUtopia plan after reobserving a stable TCP endpoint miss."""

from robot_base.records import ENDPOINT_RETRY_ACTIONS, ENDPOINT_RETRY_REQUIRED


def execute_tcp_plan(session, actions, observation, views, *, replan):
    """Run the plan once and rebuild only the unexecuted part after a miss.

    replan(current_observation, actions, missed_index) updates the motion and
    any dependent targets while keeping the order of the plan.
    """
    index = 0
    while index < len(actions):
        pending = actions[index:]
        reports = session.execute_plan(
            pending, measurement_id=observation["measurement_id"],
            retry_endpoint=any(action.name in ENDPOINT_RETRY_ACTIONS for action in pending),
        )
        result = reports[-1]
        if result["status"] != ENDPOINT_RETRY_REQUIRED:
            return result["success"]

        index += len(reports) - 1
        while result["status"] == ENDPOINT_RETRY_REQUIRED:
            observation = session.observe(views)
            try:
                actions = replan(observation, actions, index)
            except ValueError as exc:
                print(f"TCP endpoint correction could not locate the target: {exc}", flush=True)
                return False
            result, = session.execute_plan(
                [actions[index]], measurement_id=observation["measurement_id"], retry_endpoint=True,
            )
        if not result["success"]:
            return False

        index += 1
        if index < len(actions):
            observation = session.observe(views)
    return True
