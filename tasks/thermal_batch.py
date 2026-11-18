"""Execute repeated-seed formal thermal console episodes from a frozen parent run."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from platform_adapter.autobio_v2 import AutoBioV2Adapter, AutoBioV2Controller
from robot_base.evaluation import score_episode, wilson_interval
from robot_base.experiment import VisualReview, _read, _utc
from robot_base.io import sha256, write_json
from robot_base.qualification import verify_qualification
from robot_base.session import RobotSession
from tasks import thermal_console_v2 as console

PARENT = ROOT / 'results/thermal_open_v2/run'
BATCH = ROOT / 'results/thermal_open_v2/test_seed200_100'
QUAL = ROOT / 'results/thermal_open_v2/calibration_q3/qualification.json'
TOOL = dict(position_m=[0, 0, 0], quaternion_wxyz=[1, 0, 0, 0])
IDENTITY = dict(platform='AutoBio', robot='UR5e-2f85', adapter_revision='v2_original_gripper_joint_hold',
                configuration={name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
                               for name in ('platform_adapter/autobio.py',
                                            'platform_adapter/autobio_v2.py', 'tasks/autobio_assets.json')})


def initialize():
    if BATCH.exists():
        return
    parent_freeze = _read(PARENT / 'freeze.json')
    parent_experiment = _read(PARENT / 'experiment.json')
    ref_success = _read(PARENT / parent_freeze['first_success'] / 'episode.json')
    assert ref_success['score']['success_within_original_deadline']
    ids = [f'test_{i:03d}_200' for i in range(100)]
    definition = {
        'protocol': 'AGENTS.md + docs/DEVELOPMENT_AND_TESTING.md',
        'task': 'thermal_cycler_open', 'phase': 'test', 'planned_rounds': 100,
        'test_layouts': ids, 'random_seed': 200,
        'seed_semantics': 'Every round calls original Task.reset(200); layout IDs are unique result slots, not distinct random seeds.',
        'original_deadline_s': 22.5, 'development_budget_s': 22.5,
        'max_grasp_attempts': 4, 'max_infrastructure_retries': 0,
        'required_verdict': 'open_released_withdrawn', 'review_source': 'self_reviewed',
        'condition': parent_experiment['spec']['condition'],
        'case_reference': {'mode': 'frozen_reference', 'success_weight': .9, 'failure_weight': .1,
                           'success': ref_success['run'],
                           'failure': 'results/thermal_open_v2/run/episodes/development/dev_0/attempt_009',
                           'test_rounds_are_not_added_to_reference': True},
        'parent_run': 'results/thermal_open_v2/run',
        'parent_freeze_sha256': sha256(PARENT / 'freeze.json'),
        'frozen_sources': parent_freeze['sources'],
        'frozen_policy': parent_freeze['policy'],
        'qualification_sha256': sha256(QUAL),
        'started_epoch': time.time(),
    }
    BATCH.mkdir(parents=True)
    write_json(BATCH / 'batch.json', definition)
    write_json(BATCH / 'progress.json', {'planned': 100, 'started': 0, 'scored': 0, 'successes': 0,
                                         'incomplete': 100, 'infrastructure_failures': 0})


def run_one(layout_id):
    definition = _read(BATCH / 'batch.json')
    if layout_id not in definition['test_layouts']:
        raise ValueError('Layout ID was not declared in the 100-round batch')
    if sha256(PARENT / 'freeze.json') != definition['parent_freeze_sha256']:
        raise ValueError('Parent frozen run changed after batch declaration')
    for name, digest in definition['frozen_sources'].items():
        if sha256(ROOT / name) != digest:
            raise ValueError(f'Frozen source changed: {name}')
    if sha256(QUAL) != definition['qualification_sha256']:
        raise ValueError('Qualification changed after batch declaration')
    if hashlib.sha256(__import__('inspect').getsource(console.policy).encode()).hexdigest() != definition['frozen_policy']['sha256']:
        raise ValueError('Policy source differs from parent frozen policy')
    if sha256(Path(__file__)) != definition['runner_sha256']:
        raise ValueError('Batch runner changed after declaration')

    directory = BATCH / 'episodes' / layout_id
    if directory.exists():
        raise ValueError('This round already has a result directory')
    directory.mkdir(parents=True)
    channel = directory / 'channel'
    channel.mkdir()
    console.CHANNEL = channel
    episode_path = directory / 'episode.json'
    episode = {'run': directory.relative_to(BATCH).as_posix(), 'phase': 'test', 'layout_id': layout_id,
               'seed': 200, 'status': 'running', 'started_epoch': time.time(), 'evaluation_started': False,
               'parent_freeze_sha256': definition['parent_freeze_sha256'],
               'frozen_sources': definition['frozen_sources'], 'policy': definition['frozen_policy']}
    write_json(episode_path, episode)
    adapter = AutoBioV2Adapter()
    arm = AutoBioV2Controller(adapter, TOOL, gripper=adapter)
    session = None
    started = time.monotonic()
    try:
        certificate = verify_qualification(QUAL, arm, IDENTITY, require_gripper=True)
        adapter.reset(layout_id, directory)
        initial_sim_s = float(adapter.sim_time_s())
        episode['evaluation_started'] = True
        write_json(episode_path, episode)

        def record(event):
            event['recorded_utc'] = _utc(time.time())
            with (directory / 'events.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')

        session = RobotSession(arm, adapter, record=record,
                               allow_gripper=certificate['gripper_passed'], max_grasp_attempts=4,
                               deadline_sim_s=initial_sim_s + 22.5)
        console.policy(session)
        before_evaluation = float(adapter.sim_time_s())
        native = adapter.evaluate()
        observation = session.observe(['table_cam_front', 'table_cam_left'])
        write_json(channel / 'review_observation.json', observation)
        print(f'WAITING REVIEW {layout_id}', flush=True)
        review_command = console.receive(channel / 'review.json')
        visual = VisualReview(review_command['verdict'],
                              tuple(frame['rgb'] for frame in observation['cameras'].values()),
                              'self_reviewed')
        score = score_episode(evaluator_passed=native['passed'], action_error=session.action_failed,
                              elapsed_sim_s=before_evaluation - initial_sim_s,
                              original_deadline_s=22.5, development_budget_s=22.5,
                              visual_verdict=visual.verdict, required_verdict='open_released_withdrawn',
                              visual_evidence=visual.evidence, review_source=visual.source)
        episode.update(status='completed', evaluator=native, visual_review={'verdict': visual.verdict,
                       'evidence': list(visual.evidence), 'source': visual.source}, score=score)
    except Exception as exc:
        episode.update(status='execution_error', reason=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        if session is not None:
            session.close()
        adapter.close()
        episode.update(finished_epoch=time.time(), wall_s=time.monotonic() - started)
        write_json(episode_path, episode)
        channel.rename(directory / 'decisions')
        update_summary()
    print(json.dumps(episode.get('score', {}), ensure_ascii=False), flush=True)


def update_summary():
    definition = _read(BATCH / 'batch.json')
    rows = []
    for path in sorted((BATCH / 'episodes').glob('*/episode.json')):
        rows.append(_read(path))
    scored = [r for r in rows if r.get('evaluation_started') and r.get('status') == 'completed']
    successes = sum(bool(r.get('score', {}).get('success_within_original_deadline')) for r in scored)
    summary = {'planned_tests': 100, 'started': len(rows), 'scored_tests': len(scored),
               'successes': successes, 'failures': sum(not r.get('score', {}).get('success_within_original_deadline') for r in scored),
               'incomplete_tests': 100 - len(scored),
               'infrastructure_failures': sum(r.get('status') == 'infrastructure_error' for r in rows),
               'execution_errors': sum(r.get('status') == 'execution_error' for r in rows),
               'success_rate': successes / len(scored) if scored else None,
               'confidence_interval_95': wilson_interval(successes, len(scored)),
               'test_wall_s': sum(r.get('wall_s', 0) for r in rows),
               'latest_update_epoch': time.time(),
               'reference_mode': definition['case_reference']['mode'],
               'review_source': definition['review_source']}
    write_json(BATCH / 'summary.json', summary)
    write_json(BATCH / 'progress.json', summary)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('layout', nargs='?')
    args = parser.parse_args()
    initialize()
    if args.layout:
        run_one(args.layout)
    else:
        update_summary()
        print(json.dumps(_read(BATCH / 'summary.json'), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
