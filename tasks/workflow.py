"""Shared AutoBio entry-point checks and per-task reporting."""

import json

from robot_base.experiment import Experiment, VisualReview
from robot_base.io import write_json
from robot_base.records import require_success
from robot_base.report import write_task_report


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
