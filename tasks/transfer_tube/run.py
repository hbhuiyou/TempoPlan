"""Local development and frozen-code tests for the original 15s transfer task."""
import argparse, hashlib, json, time
from pathlib import Path
from robot_base.experiment import Experiment, ExperimentSpec
from robot_base.qualification import calibrate
from robot_base.io import write_json
from robot_base.session import Action
from tasks.workflow import check_close_commands, open_frozen, receive_review, report
ROOT=Path(__file__).resolve().parents[2]
RESULTS=ROOT/'results/base_autobio/transfer_tube'
RUN=RESULTS/'run'
CHANNEL=RESULTS/'channel'
QUAL=RESULTS/'calibration/qualification.json'
TOOL=dict(position_m=[0,0,0],quaternion_wxyz=[1,0,0,0])
CLOSE_LIMIT = 2
IDENTITY=dict(platform='AutoBio',robot='UR5e-2f85',adapter_revision='transfer_original_insert_v1',configuration={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ('platform_adapter/autobio.py','platform_adapter/autobio_v2.py','platform_adapter/autobio_transfer.py','tasks/transfer_tube/assets.json')})
def receive(path):
    while not path.exists(): time.sleep(.05)
    return json.loads(path.read_text())
def policy(session):
    write_json(CHANNEL/'capabilities.json',session.capabilities())
    for i in range(40):
        obs=session.observe(['table_cam_front','table_cam_left']); write_json(CHANNEL/f'observation_{i:03d}.json',obs)
        print(f'WAITING {i} time={obs["sim_time_s"]:.3f} {CHANNEL}', flush=True)
        d=receive(CHANNEL/f'decision_{i:03d}.json')
        if d.get('measurement_id')!=obs['measurement_id']: raise ValueError('Current measurement required')
        if not d.get('reason') or not d.get('viewed_images') or not set(d['viewed_images']) <= {c['rgb'] for c in obs['cameras'].values()}: raise ValueError('Current inspected image evidence required')
        if d.get('finish'): return
        actions = [Action(row['name'], row.get('parameters', {})) for row in d['actions']]
        check_close_commands(actions, session.grasp_attempts, CLOSE_LIMIT)
        r = session.execute_plan(actions, measurement_id=obs['measurement_id'])
        write_json(CHANNEL/f'result_{i:03d}.json',r); print([(x['action'],x['success'],x.get('stop_reason')) for x in r],flush=True)
        if session.action_failed:return
    raise RuntimeError('Decision limit')
def review(observe):
    o=observe(['table_cam_front','table_cam_left']); write_json(CHANNEL/'review_observation.json',o); print('WAITING REVIEW',flush=True)
    return receive_review(receive(CHANNEL / 'review.json'), o)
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
        print(json.dumps(report(Experiment(RUN, ROOT), 'transfer_tube', 'AutoBio 离心管转移'), ensure_ascii=False, indent=2))
        return
    layout = args.layout or (f'test_{args.test_seed_start}' if args.phase == 'test' else 'dev_0')
    spec = ExperimentSpec(
        development_layouts=('dev_0', 'dev_1', 'dev_2'),
        test_layouts=tuple(f'test_{args.test_seed_start+i}' for i in range(args.test_count)),
        original_deadline_s=15,
        required_verdict='tube_seated_released_withdrawn_stable',
        require_gripper=True, test_review_source='self_reviewed',
        condition=dict(task='Transfer centrifuge tube', model=args.model,
            prompt_revision='transfer_tube/PROMPT.md', evaluator_revision='unmodified AutoBio Insert.check',
            max_close_commands=CLOSE_LIMIT,
            case_reference=dict(mode='frozen_reference', memory_scope='current_agent_current_experiment',
                                decision_priority='success_experience_first'),
            allowed_control_modules=['move_tcp_pose', 'move_relative', 'rotate_relative', 'hold',
                                     'open_gripper', 'close_gripper', 'set_gripper_opening'],
            online_parameter_rules='Current reviewed RGB-D and public instruction; rack CAD pitch .036; speed<=.25 angular<=1.5; offsets<=.015m'))
    files = [str(p.relative_to(ROOT)) for p in (ROOT / 'robot_base').glob('*.py')]
    files += ['platform_adapter/autobio.py', 'platform_adapter/autobio_v2.py',
              'platform_adapter/autobio_transfer.py', 'tasks/transfer_tube/run.py',
              'tasks/transfer_tube/PROMPT.md', 'tasks/transfer_tube/assets.json']
    files += ['AGENTS.md', 'docs/AUTOBIO.md', 'tasks/workflow.py']
    if args.phase == 'test':
        exp = open_frozen(RUN, ROOT, layout)
    elif args.phase == 'freeze':
        exp = Experiment(RUN, ROOT)
        exp.freeze()
        print(json.dumps(report(exp, 'transfer_tube', 'AutoBio 离心管转移'), ensure_ascii=False, indent=2))
        return
    elif args.phase == 'development':
        exp = Experiment(RUN, ROOT) if RUN.exists() else Experiment.create(
            RUN, ROOT, spec, source_files=files, qualification=QUAL)
    from platform_adapter.autobio_transfer import TransferAdapter, AutoBioV2Controller
    start = time.time()
    adapter = TransferAdapter()
    arm = AutoBioV2Controller(adapter, TOOL, gripper=adapter)
    try:
        if args.phase == 'calibrate':
            adapter.reset('cal_0', RESULTS / 'calibration_images')
            adapter.deadline = float(adapter.task.time_limit)
            certificate = calibrate(
                QUAL.parent, arm, adapter, IDENTITY,
                translation_world_m=[0,0,.01], rotation_vector_world_rad=[0,0,.05],
                speed_m_s=.05, angular_speed_rad_s=.3,
                position_tolerance_m=.005, orientation_tolerance_rad=.03, gripper=True)
            write_json(QUAL.parent / 'wall.json', dict(start_epoch=start, end_epoch=time.time()))
            print(certificate)
            return
        original_reset = adapter.reset

        def reset(layout_id, directory):
            global CHANNEL
            original_reset(layout_id, directory)
            CHANNEL = directory / 'decisions'
            write_json(CHANNEL / 'instruction.json', dict(instruction=adapter.instruction()))
        adapter.reset = reset
        try:
            episode = exp.run(args.phase, layout, arm=arm, platform=adapter, identity=IDENTITY,
                              policy=policy, review=review)
            write_json(CHANNEL / 'episode_result.json', episode)
            print(episode.get('score'), flush=True)
        finally:
            report(exp, 'transfer_tube', 'AutoBio 离心管转移')
    finally:
        adapter.close()

if __name__ == '__main__':
    main()
