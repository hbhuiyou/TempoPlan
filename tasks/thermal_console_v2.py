"""Local development or frozen-code testing under the original deadline."""
import argparse
import hashlib
import json
from pathlib import Path
import time

from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.io import write_json
from robot_base.qualification import calibrate
from robot_base.session import Action

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'results/thermal_open_v2'
RUN = RESULTS / 'run'
CHANNEL = RESULTS / 'channel'
QUAL = RESULTS / 'calibration/qualification.json'
TOOL = dict(position_m=[0, 0, 0], quaternion_wxyz=[1, 0, 0, 0])
IDENTITY = dict(platform='AutoBio', robot='UR5e-2f85', adapter_revision='v2_original_gripper_joint_hold',
                configuration={name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
                               for name in ('platform_adapter/autobio.py',
                                            'platform_adapter/autobio_v2.py', 'tasks/autobio_assets.json')})


def receive(path):
    while not path.exists():
        time.sleep(.05)
    return json.loads(path.read_text())


def policy(session):
    write_json(CHANNEL / 'capabilities.json', session.capabilities())
    for index in range(80):
        obs = session.observe(['table_cam_front', 'table_cam_left'])
        write_json(CHANNEL / f'observation_{index:03d}.json', obs)
        print(f'WAITING {index} time={obs["sim_time_s"]:.3f}', flush=True)
        start = time.monotonic()
        command = receive(CHANNEL / f'decision_{index:03d}.json')
        if command.get('finish'):
            return
        if command.get('measurement_id') != obs['measurement_id']:
            raise ValueError('Decision must name current measurement')
        actual_images = {f['rgb'] for f in obs['cameras'].values()}
        if not command.get('reason') or not command.get('viewed_images') or not set(command['viewed_images']) <= actual_images:
            raise ValueError('Name current reviewed images and decision reason')
        actions = [Action(row['name'], row.get('parameters', {})) for row in command['actions']]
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
    result = receive(CHANNEL / 'review.json')
    return VisualReview(result['verdict'], tuple(f['rgb'] for f in obs['cameras'].values()), 'self_reviewed')


def main(argv=None):
    global RESULTS, RUN, CHANNEL, QUAL
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=['calibrate', 'development', 'freeze', 'test', 'status'])
    parser.add_argument('layout', nargs='?')
    parser.add_argument('--directory', type=Path, default=RESULTS)
    parser.add_argument('--qualification', type=Path)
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
        print(json.dumps(Experiment(RUN, ROOT).summary(), ensure_ascii=False, indent=2))
        return
    args.layout = args.layout or (f'test_{args.test_seed_start}' if args.phase == 'test' else 'dev_0')
    spec = ExperimentSpec(
        development_layouts=('dev_0',),
        test_layouts=tuple(f'test_{args.test_seed_start+i}' for i in range(args.test_count)),
        original_deadline_s=22.5, development_budget_s=22.5, max_grasp_attempts=4,
        require_gripper=True, required_verdict='open_released_withdrawn',
        test_review_source='self_reviewed',
        condition=dict(model='local agent; record exact model in experiment metadata',
            prompt_revision='thermal_prompt_v2.md',
            evaluator_revision='unmodified AutoBio ThermalCyclerManipulate.check',
            allowed_control_modules=['move_tcp_pose', 'move_relative', 'rotate_relative',
                                     'hold', 'open_gripper', 'close_gripper', 'set_gripper_opening'],
            online_parameter_rules='Current reviewed RGB-D; declared CAD angles and frames, waypoints, speed<=.25, angular<=1.5, offsets<=.015m, opening in [0,1], release order and hold times.',
            case_reference=dict(mode='frozen_reference', memory_scope='current_agent_current_experiment',
                                decision_priority='success_experience_first'),
            layout_scope='Original AutoBio reset seeds; instrument fixed.'))
    files = [str(p.relative_to(ROOT)) for p in (ROOT / 'robot_base').glob('*.py')]
    files += ['platform_adapter/autobio.py', 'platform_adapter/autobio_v2.py',
              'tasks/thermal_console_v2.py', 'tasks/thermal_decide_v2.py',
              'tasks/thermal_prompt_v2.md', 'tasks/thermal_geometry.py', 'tasks/autobio_assets.json']
    if args.phase != 'calibrate':
        exp = Experiment(RUN, ROOT) if RUN.exists() else Experiment.create(
            RUN, ROOT, spec, source_files=files, qualification=QUAL)
        if args.phase == 'freeze':
            exp.freeze(policy=policy)
        if args.phase == 'freeze':
            print(json.dumps(exp.summary(), ensure_ascii=False, indent=2))
            return
        if args.phase == 'test' and not (RUN / 'freeze.json').exists():
            raise ValueError('Complete a development success before testing; this experiment has no freeze.json')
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
        CHANNEL.mkdir(parents=True, exist_ok=False)
        write_json(CHANNEL / 'initialization.json', dict(start_epoch=init_start, end_epoch=time.time()))
        try:
            episode = exp.run(args.phase, args.layout, arm=arm, platform=a, identity=IDENTITY,
                              policy=policy, review=review)
            write_json(CHANNEL / 'episode_result.json', episode)
            print(json.dumps(episode.get('score', {})), flush=True)
        finally:
            write_json(RUN / 'summary.json', exp.summary())
            directory = getattr(a, 'directory', None)
            if directory is not None and directory.is_relative_to(RUN / 'episodes') and CHANNEL.exists():
                CHANNEL.rename(directory / 'decisions')
    finally:
        a.close()


if __name__ == '__main__':
    main()
