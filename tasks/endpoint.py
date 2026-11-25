"""Resume a LabUtopia plan after reobserving an interrupted TCP move."""

from robot_base.records import TCP_RETRY_STATUSES


def execute_tcp_plan(session, actions, observation, views, *, replan):
    """Run the plan once and rebuild only the unexecuted part after a miss.

    replan(current_observation, actions, missed_index) updates the motion and
    any dependent targets while keeping the order of the plan.
    """
    index = 0
    while index < len(actions):
        reports = session.execute_plan(actions[index:], measurement_id=observation["measurement_id"])
        result = reports[-1]
        if result["status"] not in TCP_RETRY_STATUSES:
            return result["success"]

        index += len(reports) - 1
        while result["status"] in TCP_RETRY_STATUSES:
            observation = session.observe(views)
            try:
                actions = replan(observation, actions, index)
            except ValueError as exc:
                print(f"TCP recovery could not locate the target: {exc}", flush=True)
                return False
            result, = session.execute_plan(
                [actions[index]], measurement_id=observation["measurement_id"],
            )
        if not result["success"]:
            return False

        index += 1
        if index < len(actions):
            observation = session.observe(views)
    return True
