"""Shared AutoBio entry-point checks and per-task reporting."""

import json
import time

from robot_base.experiment import Experiment, VisualReview
from robot_base.io import write_json
from robot_base.records import TCP_ACTIONS, require_success
from robot_base.report import write_task_report
from robot_base.session import Action


def receive_validated(path, validate):
    """Keep an observation live while the agent corrects invalid input."""
    rejected = 0
    while True:
        while not path.exists():
            time.sleep(.05)
        try:
            message = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(message, dict):
                raise ValueError("Submit a JSON object")
            return validate(message)
        except (ValueError, TypeError, KeyError, OSError) as exc:
            archived = path.with_name(f"{path.stem}.rejected_{rejected:03d}.json")
            write_json(archived.with_suffix(".error.json"), {"error": str(exc)})
            path.replace(archived)
            print(f"REJECTED {path.name}: {exc}. Resubmit {path}", flush=True)
            rejected += 1


def validate_decision_evidence(decision, observation):
    images = decision.get("viewed_images")
    paths = {camera["rgb"] for camera in observation["cameras"].values()}
    reason = decision.get("reason")
    if (decision.get("measurement_id") != observation["measurement_id"]
            or not isinstance(images, list) or not images
            or any(not isinstance(path, str) or path not in paths for path in images)
            or not isinstance(reason, str) or not reason.strip()):
        raise ValueError("Supply the current measurement ID, reviewed RGB paths and decision rationale")


def check_tcp_recovery(actions):
    if len(actions) != 1 or actions[0].name not in TCP_ACTIONS:
        raise ValueError("Inspect the new images and submit a single TCP action to recover")


def receive_task_plan(path, observation, session, close_limit):
    def validate(command):
        validate_decision_evidence(command, observation)
        if command.get("finish"):
            return None
        actions = [Action(row["name"], row.get("parameters", {})) for row in command["actions"]]
        if session.retry_pending:
            check_tcp_recovery(actions)
        check_close_commands(actions, session.grasp_attempts, close_limit)
        return actions

    return receive_validated(path, validate)


def open_frozen(directory, root, layout):
    require_success(directory)
    definition = json.loads((directory / 'experiment.json').read_text(encoding='utf-8'))
    if layout not in definition['spec']['test_layouts']:
        raise ValueError(f'Undeclared formal layout: {layout}')
    experiment = Experiment(directory, root)
    experiment._verify_freeze(definition)
    return experiment


def report(experiment, task_id, label):
    episodes = experiment.episodes()
    summary = experiment.summary(detail=True, episodes=episodes)
    write_json(experiment.directory / 'summary.json', summary)
    write_task_report(experiment, task_id=task_id, label=label, summary=summary, episodes=episodes)
    return summary


def receive_review(reply, observation):
    allowed = {frame['rgb'] for frame in observation['cameras'].values()}
    viewed = reply.get('viewed_images')
    reason = reply.get('reason')
    if (reply.get('measurement_id') != observation['measurement_id']
            or not isinstance(viewed, list) or not viewed or not set(viewed) <= allowed
            or not isinstance(reason, str) or not reason.strip()):
        raise ValueError('Final review must cite the current measurement, inspected images and rationale')
    return VisualReview(reply['verdict'], tuple(viewed), 'self_reviewed')


def check_close_commands(actions, previous, limit):
    if previous + sum(action.name == 'close_gripper' for action in actions) > limit:
        raise ValueError(f'Gripper close-command limit exceeded ({limit})')
