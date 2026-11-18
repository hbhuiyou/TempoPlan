"""File-backed model decisions over Base; all requests and responses persist."""
import argparse
import json
from pathlib import Path
import time

from robot_base.controller import ContinuousController
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.io import write_json
from robot_base.session import Action
from platform_adapter.autobio import AutoBioAdapter, AutoBioController

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / 'results/thermal_open/run_v1'
CHANNEL = ROOT / 'results/thermal_open/channel'
IDENTITY = dict(platform='AutoBio', robot='UR5e-2f85', adapter_revision='v4',
                configuration='original thermal scene; dt=.01; servo damped 1e-5; gripper open0 partial170 close240; full release measured98%')


def receive(path):
    while not path.exists():
        time.sleep(.1)
    return json.loads(path.read_text())


def policy(session):
    capabilities = session.capabilities()
    write_json(CHANNEL / 'capabilities.json', capabilities)
    index = 0
    while True:
        observation = session.observe(['table_cam_front', 'table_cam_left'])
        write_json(CHANNEL / f'observation_{index:03d}.json', observation)
        print(f'WAITING decision {index} time={observation["sim_time_s"]:.3f}', flush=True)
        command = receive(CHANNEL / f'decision_{index:03d}.json')
        if command.get('finish'):
            return
        if not command.get('reason') or not command.get('viewed_images'):
            raise ValueError('Record current visual evidence and decision reason')
        actions = [Action(row['name'], row.get('parameters', {})) for row in command['actions']]
        result = session.execute_plan(actions, measurement_id=observation['measurement_id'])
        write_json(CHANNEL / f'result_{index:03d}.json', result)
        print([(r['action'], r['success'], r.get('reason')) for r in result], flush=True)
        if session.action_failed:
            return
        index += 1


def review(observe):
    observation = observe(['table_cam_front', 'table_cam_left'])
    write_json(CHANNEL / 'review_observation.json', observation)
    print('WAITING visual review', flush=True)
    verdict = receive(CHANNEL / 'review.json')
    return VisualReview(verdict['verdict'], tuple(
        frame['rgb'] for frame in observation['cameras'].values()), 'self_reviewed')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=['development', 'test'])
    parser.add_argument('layout')
    args = parser.parse_args()
    CHANNEL.mkdir(parents=True, exist_ok=False)
    a = AutoBioAdapter()
    arm = AutoBioController(a, dict(position_m=[0, 0, 0], quaternion_wxyz=[1, 0, 0, 0]), gripper=a)
    if not RUN.exists():
        spec = ExperimentSpec(development_layouts=('dev_0',),
            test_layouts=tuple(f'test_{i}' for i in range(100, 105)),
            original_deadline_s=22.5, development_budget_s=60,
            required_verdict='open_released_withdrawn', max_grasp_attempts=4,
            require_gripper=True, test_review_source='self_reviewed',
            condition=dict(model='GPT-6 agent (session default)', prompt_revision='thermal_prompt.md',
                evaluator_revision='AutoBio ThermalCyclerManipulate.check original',
                case_reference=dict(mode='frozen_reference', success_weight=.9, failure_weight=.1),
                allowed_control_modules=['move_tcp_pose', 'move_relative', 'rotate_relative', 'hold',
                                         'open_gripper', 'close_gripper'],
                online_parameter_rules='Current visually inspected RGB-D + public CAD; rules in thermal_prompt.md',
                layouts='Original AutoBio reset seed; independent held-out arm initializations, instrument fixed'))
        exp = Experiment.create(RUN, ROOT, spec,
            source_files=['platform_adapter/autobio.py', 'tasks/thermal_console.py',
                          'tasks/thermal_geometry.py', 'tasks/thermal_prompt.md'],
            qualification=ROOT / 'results/thermal_open/calibration_v4/qualification.json')
    else:
        exp = Experiment(RUN, ROOT)
    try:
        episode = exp.run(args.phase, args.layout, arm=arm, platform=a,
                          identity=IDENTITY, policy=policy, review=review)
        write_json(CHANNEL / 'episode_result.json', episode)
        write_json(RUN / 'summary.json', exp.summary())
        print(json.dumps(episode.get('score', {})), flush=True)
    finally:
        a.close()


if __name__ == '__main__':
    main()
