"""Local development or frozen-code testing under the original deadline."""
import argparse
import hashlib
import json
from pathlib import Path
import time

from robot_base.experiment import Experiment, ExperimentSpec
from robot_base.io import write_json
from robot_base.qualification import calibrate
from robot_base.session import Action
from tasks.workflow import check_close_commands, open_frozen, receive_review, report

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / 'results/base_autobio/thermal_open'
RUN = RESULTS / 'run'
CHANNEL = RESULTS / 'channel'
QUAL = RESULTS / 'calibration/qualification.json'
TOOL = dict(position_m=[0, 0, 0], quaternion_wxyz=[1, 0, 0, 0])
CLOSE_LIMIT = 4
IDENTITY = dict(platform='AutoBio', robot='UR5e-2f85', adapter_revision='v2_original_gripper_joint_hold',
                configuration={name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
                               for name in ('platform_adapter/autobio.py',
                                            'platform_adapter/autobio_v2.py', 'tasks/thermal_open/assets.json')})


def receive(path):
    while not path.exists():
        time.sleep(.05)
    return json.loads(path.read_text())


def policy(session):
    write_json(CHANNEL / 'capabilities.json', session.capabilities())
    for index in range(80):
        obs = session.observe(['table_cam_front', 'table_cam_left'])
        write_json(CHANNEL / f'observation_{index:03d}.json', obs)
        print(f'WAITING {index} time={obs["sim_time_s"]:.3f} {CHANNEL}', flush=True)
        start = time.monotonic()
        command = receive(CHANNEL / f'decision_{index:03d}.json')
        if command.get('measurement_id') != obs['measurement_id']:
            raise ValueError('Decision must name current measurement')
        actual_images = {f['rgb'] for f in obs['cameras'].values()}
        if not command.get('reason') or not command.get('viewed_images') or not set(command['viewed_images']) <= actual_images:
            raise ValueError('Name current reviewed images and decision reason')
        if command.get('finish'):
            return
        actions = [Action(row['name'], row.get('parameters', {})) for row in command['actions']]
        check_close_commands(actions, session.grasp_attempts, CLOSE_LIMIT)
        result = session.execute_plan(actions, measurement_id=obs['measurement_id'])
        write_json(CHANNEL / f'result_{index:03d}.json', result)
        write_json(CHANNEL / f'decision_timing_{index:03d}.json',
                   dict(decision_and_action_wall_s=time.monotonic() - start))
        print([(r['action'], r['success'], r.get('stop_reason')) for r in result], flush=True)
        if session.action_failed:
            return
    raise RuntimeError('Maximum 80 observed decisions reached')


def review(observe):
    obs = observe(['table_cam_front', 'table_cam_left'])
    write_json(CHANNEL / 'review_observation.json', obs)
    print('WAITING REVIEW', flush=True)
    return receive_review(receive(CHANNEL / 'review.json'), obs)


def main(argv=None):
    global RESULTS, RUN, CHANNEL, QUAL
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=['calibrate', 'development', 'freeze', 'test', 'status'])
    parser.add_argument('layout', nargs='?')
    parser.add_argument('--directory', type=Path, default=RESULTS)
    parser.add_argument('--qualification', type=Path)
    parser.add_argument('--model', default='local agent; record exact model in experiment metadata')
    parser.add_argument('--test-count', type=int, default=100)
    parser.add_argument('--test-seed-start', type=int, default=200)
    args = parser.parse_args(argv)
    if args.test_count < 1 or args.test_seed_start < 0:
        parser.error('Declare a positive test count and nonnegative seed start')
    RESULTS = args.directory.resolve()
    if not RESULTS.is_relative_to(ROOT):
        parser.error('--directory must stay inside the project')
    RUN = RESULTS / 'run'
    CHANNEL = RESULTS / 'channel'
    QUAL = args.qualification.resolve() if args.qualification else RESULTS / 'calibration/qualification.json'
    if args.phase == 'status':
        print(json.dumps(report(Experiment(RUN, ROOT), 'thermal_open', 'AutoBio 热循环仪开盖'), ensure_ascii=False, indent=2))
        return
    args.layout = args.layout or (f'test_{args.test_seed_start}' if args.phase == 'test' else 'dev_0')
    spec = ExperimentSpec(
        development_layouts=('dev_0',),
        test_layouts=tuple(f'test_{args.test_seed_start+i}' for i in range(args.test_count)),
        original_deadline_s=22.5,
        require_gripper=True, required_verdict='open_released_withdrawn',
        test_review_source='self_reviewed',
        condition=dict(model=args.model,
            prompt_revision='thermal_open/PROMPT.md',
            evaluator_revision='unmodified AutoBio ThermalCyclerManipulate.check',
            allowed_control_modules=['move_tcp_pose', 'move_relative', 'rotate_relative',
                                     'hold', 'open_gripper', 'close_gripper', 'set_gripper_opening'],
            online_parameter_rules='Current reviewed RGB-D; declared CAD angles and frames, waypoints, speed<=.25, angular<=1.5, offsets<=.015m, opening in [0,1], release order and hold times.',
            max_close_commands=CLOSE_LIMIT,
            case_reference=dict(mode='frozen_reference', memory_scope='current_agent_current_experiment',
                                decision_priority='success_experience_first'),
            layout_scope='Original AutoBio reset seeds; instrument fixed.'))
    files = [str(p.relative_to(ROOT)) for p in (ROOT / 'robot_base').glob('*.py')]
    files += ['platform_adapter/autobio.py', 'platform_adapter/autobio_v2.py',
              'tasks/thermal_open/run.py', 'tasks/thermal_open/decide.py',
              'tasks/thermal_open/PROMPT.md', 'tasks/thermal_open/geometry.py', 'tasks/thermal_open/assets.json']
    files += ['AGENTS.md', 'docs/AUTOBIO.md', 'tasks/workflow.py']
    if args.phase == 'test':
        exp = open_frozen(RUN, ROOT, args.layout)
    elif args.phase == 'freeze':
        exp = Experiment(RUN, ROOT)
        exp.freeze()
        print(json.dumps(report(exp, 'thermal_open', 'AutoBio 热循环仪开盖'), ensure_ascii=False, indent=2))
        return
    elif args.phase == 'development':
        exp = Experiment(RUN, ROOT) if RUN.exists() else Experiment.create(
            RUN, ROOT, spec, source_files=files, qualification=QUAL)
    from platform_adapter.autobio_v2 import AutoBioV2Adapter, AutoBioV2Controller
    init_start = time.time()
    a = AutoBioV2Adapter()
    arm = AutoBioV2Controller(a, TOOL, gripper=a)
    try:
        if args.phase == 'calibrate':
            a.reset('cal_0', RESULTS / 'calibration_images')
            print(calibrate(QUAL.parent, arm, a, IDENTITY,
                translation_world_m=[0, 0, .01], rotation_vector_world_rad=[0, 0, .05],
                speed_m_s=.05, angular_speed_rad_s=.3,
                position_tolerance_m=.005, orientation_tolerance_rad=.03, gripper=True))
            write_json(QUAL.parent / 'wall.json', dict(start_epoch=init_start, end_epoch=time.time(),
                                                      includes_scene_initialization=True))
            return
        original_reset = a.reset

        def reset(layout_id, directory):
            global CHANNEL
            original_reset(layout_id, directory)
            CHANNEL = directory / 'decisions'
            write_json(CHANNEL / 'initialization.json', dict(start_epoch=init_start, end_epoch=time.time()))

        a.reset = reset
        try:
            episode = exp.run(args.phase, args.layout, arm=arm, platform=a, identity=IDENTITY,
                              policy=policy, review=review)
            write_json(CHANNEL / 'episode_result.json', episode)
            print(json.dumps(episode.get('score', {})), flush=True)
        finally:
            report(exp, 'thermal_open', 'AutoBio 热循环仪开盖')
    finally:
        a.close()


if __name__ == '__main__':
    main()
