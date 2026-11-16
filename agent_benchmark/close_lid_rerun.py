"""Isolated 100-episode seed0 rerun for close_the_centrifuge_lid.

Uses the existing frozen bridge and exact canonical seed0 layouts.
Current RGB-D observations still determine every contact point.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from ablation.io import write_json, sha256, archive_depths
from cap.equipment import ROOT, add_pipette


STUDY = ROOT / 'results/agent_benchmark/close_centrifuge_lid_seed0_rerun100_20261116'
TASKS = [('close_the_centrifuge_lid', '关闭离心机盖', 'legacy')]
QUALIFICATION = ROOT / 'results/portable_motion_20261112/pick_up_the_tube/franka_panda/dev_00/continuous_qualify_v1/qualification.json'


def stamp():
    return datetime.now(timezone.utc).isoformat()


def frozen_files():
    paths = []
    for directory in ['cap', 'ablation', 'modular', 'recovery', 'generalization', 'cross_robot', 'redevelopment', 'agent_benchmark']:
        paths.extend((ROOT/directory).glob('*.py'))
    paths.extend((ROOT/'config/cross_robot_tools').glob('franka_panda.json'))
    paths.append(QUALIFICATION)
    return sorted(set(paths))


def make_layouts(seed=0, count=100):
    import numpy as np
    add_pipette()
    from Data.task_registry import get_task_preset
    from Data.DomainRandomization.sampling import sample_group_offsets
    rng = np.random.default_rng(seed)
    rows = []
    for task, _, _ in TASKS:
        config = get_task_preset(task).domain_randomization
        if any(g.surface_placement is not None for g in config.translation_groups):
            raise ValueError('Surface-constrained tasks need a declared surface sampler')
        for i in range(count):
            rows.append({'task': task, 'id': f'test_{i:03}', 'split': 'test',
                         'group_offsets': sample_group_offsets(config, rng)})
    return {'seed': seed, 'generator': 'numpy.default_rng, one stream, catalog order',
            'count_per_task': count, 'placements': rows,
            'policy_access': 'Offsets are evaluator/environment data, not controller targets.'}


def prepare():
    if STUDY.exists():
        verify_freeze()
        return status()
    from recovery.run import verify_base
    verify_base()
    add_pipette()
    from Data.task_registry import get_task_preset, get_task_timeout_seconds
    old = json.loads((ROOT/'results/generalization_20261110/summary.json').read_text())
    recent = json.loads((ROOT/'results/redevelopment_20261113/development_ledger.json').read_text())
    successes = {}
    for item in old['tasks']:
        successful = [e for e in item.get('episodes', []) if e.get('split') == 'dev' and e.get('success')]
        if successful:
            successes[item['task']] = successful[-1]['run']
    for task, item in recent['tasks'].items():
        if item.get('first_success'):
            successes[task] = str(ROOT/item['first_success']['run'])
    for task, _, _ in TASKS:
        if task not in successes:
            raise ValueError('Task lacks completed development: '+task)
    layouts = json.loads((ROOT/'results/agent_benchmark/current_model_seed0_100_20261115/layouts.json').read_text())
    # All artifacts are new. Historical ledgers and successful runs are read only.
    STUDY.mkdir(parents=True, exist_ok=False)
    write_json(STUDY/'layouts.json', layouts)
    catalog = []
    for task, label, backend in TASKS:
        preset = get_task_preset(task)
        assert preset.robot_id == 'franka_panda'
        catalog.append({'task': task, 'label': label, 'backend': backend,
                        'robot': preset.robot_id, 'deadline_sim_s': get_task_timeout_seconds(preset),
                        'successful_development_evidence': successes[task]})
    write_json(STUDY/'protocol.json', {
        'created_at': stamp(), 'seed': 0, 'count_per_task': 100, 'planned_total': 100,
        'agent': 'current interactive model session', 'exact_model_deployment_id': None,
        'knowledge_condition': 'successful historical exemplars only; exact seed0 rerun layouts; no historical failures exposed',
        'exemplar_weights': {'successful': 0.90, 'unsuccessful': 0.10},
        'weight_note': '90/10 rule retained. Historical failure samples are excluded from exemplar context as explicitly requested; therefore only successful prior cases inform decisions.',
        'historical_layout_note': 'Reproduction on the exact canonical seed0 layouts, not unseen generalization. Old records remain intact in the source batch.',
        'phase': 'test_only', 'task_policy_changes_allowed': False,
        'max_grasp_attempts': 2, 'timing_condition': 'original task deadlines',
        'task_catalog': catalog,
        'exclusions': ['open_the_water_bath_lid', 'open_the_centrifuge_lid',
                       'place_the_conical_flask_on_the_orbital_shaker',
                       'grasp_erlenmeyer_flask_from_orbital_shaker', 'microscope_observation', 'beaker_tasks'],
        'scope_note': 'Single-task isolated rerun: close_the_centrifuge_lid, 100 layouts from canonical seed0 manifest.',
        'visual_review': 'Current model actually views images. No independent second reviewer is available; results are self_reviewed/provisional.',
        'fixed_views': ['top', 'main'],
        'observer_repositioning': 'Only completed Petri strategy may move its main observer using current RGB-D anchors.',
        'wrist': 'RGB only, if existing strategy needs it; all use must be logged.',
        'randomness': 'Layout RNG seed0; Python/NumPy/Torch initialization seed0. GPU physics not claimed bitwise deterministic.',
        'infrastructure': 'Pre-evaluation startup failures do not count toward100. After evaluation, interruption requires evidence and separate exclusion record.',
        'layout_manifest_sha256': sha256(STUDY/'layouts.json'),
        'first_source_summary_sha256': sha256(ROOT/'results/generalization_20261110/summary.json'),
        'recent_ledger_sha256': sha256(ROOT/'results/redevelopment_20261113/development_ledger.json'),
    })
    # Only the four historical positive exemplars are in the reference manifest.
    exemplar_root = ROOT/'results/agent_benchmark/current_model_seed0_100_20261115/test/close_the_centrifuge_lid'
    exemplars = []
    for i in range(4):
        run_dir = exemplar_root/f'test_{i:03}'/'run_00'
        result = json.loads((run_dir/'result.json').read_text())
        if not result.get('success'):
            raise ValueError('Declared positive exemplar is not successful')
        decisions = sorted((run_dir/'decisions').glob('*.json'))
        exemplars.append({'run': str(run_dir.relative_to(ROOT)),
                          'result_sha256': sha256(run_dir/'result.json'),
                          'decision_files': {f.name: sha256(f) for f in decisions},
                          'status': 'successful',
                          'policy_summary': 'fresh top-view free-edge localization; frozen contact approach; bounded downward close push; inspect, settle if needed, lift and hold'})
    write_json(STUDY/'successful_exemplars.json', {'scope': 'historical successful samples only',
        'weights': {'successful': 0.90, 'unsuccessful': 0.10},
        'historical_failure_samples_in_context': 0,
        'note': 'Only successful history is provided as reference per user instruction; failed historical cases are not consulted.',
        'exemplars': exemplars})
    protocol = json.loads((STUDY/'protocol.json').read_text())
    protocol['successful_exemplars_sha256'] = sha256(STUDY/'successful_exemplars.json')
    write_json(STUDY/'protocol.json', protocol)
    sources = {}
    for source in frozen_files():
        rel = source.relative_to(ROOT)
        dest = STUDY/'source_snapshot'/rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, dest)
        sources[str(rel)] = sha256(source)
    write_json(STUDY/'freeze.json', {'created_at': stamp(), 'files': sources,
        'protocol_sha256': sha256(STUDY/'protocol.json'),
        'layouts_sha256': sha256(STUDY/'layouts.json'),
        'snapshot': 'All listed controller/helper/launcher files are frozen before first test.'})
    write_json(STUDY/'ledger.json', {'created_at': stamp(), 'phase': 'formal_test',
        'planned_per_task': 100, 'seed': 0,
        'tasks': {task: {'planned': 100, 'episodes': []} for task, _, _ in TASKS}})
    return status()


def verify_freeze():
    data = json.loads((STUDY/'freeze.json').read_text())
    for rel, expected in data['files'].items():
        if sha256(ROOT/rel) != expected or sha256(STUDY/'source_snapshot'/rel) != expected:
            raise ValueError('Frozen source changed: '+rel)
    for name in ['protocol', 'layouts']:
        if sha256(STUDY/f'{name}.json') != data[f'{name}_sha256']:
            raise ValueError('Frozen study file changed: '+name)
    return data


def gpu_preflight():
    program = ('import json,torch; '
               'print(json.dumps({"cuda":torch.cuda.is_available(),"count":torch.cuda.device_count(),'
               '"gpu":torch.cuda.get_device_name(0) if torch.cuda.is_available() else None}))')
    p = subprocess.run(['/isaac-sim/python.sh', '-c', program], capture_output=True, text=True, timeout=60)
    lines = [s for s in p.stdout.splitlines() if s.startswith('{')]
    if p.returncode or not lines:
        raise RuntimeError('CUDA preflight could not execute: '+p.stderr[-1000:])
    result = json.loads(lines[-1]); result['checked_at'] = stamp()
    folder = STUDY/'preflight'; folder.mkdir(exist_ok=True)
    write_json(folder/f'{time.time_ns()}.json', result)
    if not result['cuda'] or result['count'] < 1:
        raise RuntimeError('CUDA/GPU unavailable; no task episode started or counted')
    return result


def evaluate_result(native, review, task, deadline):
    """A false native result or missing final image proof can never score success."""
    required = 'released_and_stable' if task in {
        'place_the_petri_dish', 'place_the_pipette_on_the_pipette_stand',
        'place_the_centrifuge_tube_on_the_balance'} else 'task_complete'
    verified = review.get('verdict') == required and bool(review.get('image_evidence'))
    passed = bool(native.get('success') and not native.get('action_error') and verified
                  and native.get('elapsed_sim_s', math.inf) <= deadline+1e-6)
    reason = native.get('reason', 'native_result_missing')
    if native.get('success') and not verified:
        reason = 'final_visual_completion_not_verified'
    if native.get('elapsed_sim_s', math.inf) > deadline+1e-6:
        reason = 'original_deadline_exceeded'
    return {**native, 'success': passed, 'native_success': bool(native.get('success')),
            'visual_verdict': review.get('verdict', 'missing'),
            'visual_review_status': 'self_reviewed_provisional',
            'original_deadline_met': native.get('elapsed_sim_s', math.inf) <= deadline+1e-6,
            'reason': reason}


def run(task, index):
    verify_freeze()
    if task not in dict((t, b) for t, _, b in TASKS) or not 0 <= index < 100:
        raise ValueError('Only declared tasks and test indices0..99 are allowed')
    ledger = json.loads((STUDY/'ledger.json').read_text())
    layout = f'test_{index:03}'
    previous = [e for e in ledger['tasks'][task]['episodes'] if e['layout'] == layout]
    if any(e.get('counted', False) for e in previous):
        raise ValueError('Layout already started a scored episode; no silent repeat')
    if any(e['status'] in {'launching', 'running'} for e in previous):
        raise ValueError('An existing launch must be reconciled before retry')
    gpu = gpu_preflight()
    catalog = json.loads((STUDY/'protocol.json').read_text())['task_catalog']
    spec = next(s for s in catalog if s['task'] == task)
    folder = STUDY/'test'/task/layout/f'run_{len(previous):02}'
    folder.mkdir(parents=True, exist_ok=False)
    source = json.loads((STUDY/'freeze.json').read_text())
    write_json(folder/'source_manifest.json', {
        'task': task, 'robot': 'franka_panda', 'split': 'test', 'layout': layout,
        'files': source['files'], 'motion_policy': 'continuous' if spec['backend'] != 'legacy' else 'frozen_v2',
        'backend': spec['backend'], 'seed': 0, 'episode_kind': 'task',
        'budget_sim_s': spec['deadline_sim_s'], 'original_timeout_sim_s': spec['deadline_sim_s'],
        'recovery_budget_sim_s': spec['deadline_sim_s'], 'max_attempts': 2,
        'study_freeze_sha256': sha256(STUDY/'freeze.json'), 'source_snapshot': str(STUDY/'source_snapshot'),
        'layouts_sha256': sha256(STUDY/'layouts.json'), 'gpu': gpu,
        'started_epoch': time.time(), 'true_agent_origin': 'current model session, deployment ID unavailable',
        'old_origin_field_note': 'Legacy helper may contain a historical Codex label; it is not authoritative model identity.'})
    entry = {'layout': layout, 'run': str(folder.relative_to(ROOT)), 'status': 'launching',
             'counted': False, 'launch_at': stamp()}
    ledger['tasks'][task]['episodes'].append(entry); write_json(STUDY/'ledger.json', ledger)
    env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONDONTWRITEBYTECODE='1',
               PYTHONHASHSEED='0', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    command = ['/isaac-sim/python.sh', '-u', '-m', 'agent_benchmark.bridge', '--headless',
        '--run', str(folder), '--task', task, '--layout', layout, '--layouts', str(STUDY/'layouts.json'),
        '--budget', str(spec['deadline_sim_s']), '--backend', spec['backend'], '--seed', '0',
        '--robot', 'franka_panda', '--solver', 'limit_aware', '--motion-policy', 'continuous',
        '--tool', str(ROOT/'config/cross_robot_tools/franka_panda.json'), '--qualification', str(QUALIFICATION)]
    process = None
    started = time.monotonic()
    with (folder/'simulator.log').open('w') as log:
        try:
            process = subprocess.Popen(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            write_json(folder/'process.json', {'pid': process.pid, 'started_at': stamp(), 'command': command})
            while not (folder/'ready.json').exists():
                if process.poll() is not None: raise RuntimeError('Simulator startup failed; inspect simulator.log')
                if time.monotonic()-started > 240: raise TimeoutError('Simulator startup exceeded240s')
                time.sleep(.2)
            from cap.client import RobotAPI
            RobotAPI(folder).call('start_evaluation')
            entry.update(status='running', counted=True, evaluation_started_at=stamp())
            write_json(STUDY/'ledger.json', ledger)
            print(json.dumps({'ready': str(folder), 'backend': spec['backend'], 'deadline_sim_s': spec['deadline_sim_s']}, ensure_ascii=False), flush=True)
            while not (folder/'private/evaluation.json').exists():
                if process.poll() is not None: raise RuntimeError('Simulator terminated before finish')
                time.sleep(.2)
            native = json.loads((folder/'private/evaluation.json').read_text())
            review = json.loads((folder/'final_review.json').read_text()) if (folder/'final_review.json').exists() else {}
            result = evaluate_result(native, review, task, spec['deadline_sim_s'])
            if (folder/'controller_error.json').exists():
                result.update(success=False, reason='controller_execution_error')
            result.update(task=task, layout=layout, robot='franka_panda', split='test', seed=0,
                          wall_s=time.monotonic()-started, finished_at=stamp(), budget_sim_s=spec['deadline_sim_s'])
            write_json(folder/'result.json', result)
            entry.update(status='completed', success=result['success'], reason=result['reason'],
                         elapsed_sim_s=result['elapsed_sim_s'], finished_at=stamp())
            write_json(STUDY/'ledger.json', ledger)
            print(json.dumps(result, ensure_ascii=False), flush=True)
        except Exception as exc:
            entry.update(status='interrupted_after_evaluation' if entry['counted'] else 'startup_failed',
                         error=str(exc), stopped_at=stamp())
            write_json(folder/'infrastructure_error.json', entry)
            write_json(STUDY/'ledger.json', ledger)
            raise
        finally:
            if process and process.poll() is None:
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    try: process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL); process.wait()
            archive_depths(folder)
            status()


def wilson(successes, total):
    if not total: return None
    z = 1.96; p = successes/total; d = 1+z*z/total
    c = (p+z*z/(2*total))/d
    h = z*math.sqrt(p*(1-p)/total+z*z/(4*total*total))/d
    return [c-h, c+h]


def status():
    ledger = json.loads((STUDY/'ledger.json').read_text())
    rows = []
    for task, label, _ in TASKS:
        episodes = ledger['tasks'][task]['episodes']
        finished = [e for e in episodes if e['status'] == 'completed']
        successes = sum(bool(e.get('success')) for e in finished)
        rows.append({'task': task, 'label': label, 'planned': 100, 'completed': len(finished),
                     'successes': successes, 'success_rate': successes/len(finished) if finished else None,
                     'wilson_95': wilson(successes, len(finished)),
                     'started_task_episodes': sum(bool(e.get('counted')) for e in episodes),
                     'startup_failures': sum(e['status'] == 'startup_failed' for e in episodes),
                     'interrupted_after_evaluation': sum(e['status'] == 'interrupted_after_evaluation' for e in episodes)})
    summary = {'updated_at': stamp(), 'seed': 0, 'planned': 100,
               'completed': sum(r['completed'] for r in rows), 'tasks': rows,
               'review_status': 'self_reviewed_provisional',
               'complete': all(r['completed'] == 100 for r in rows)}
    write_json(STUDY/'summary.json', summary)
    text = ['# 当前模型：每任务100回合、种子0', '',
            '仅测试已开发成功的9项；按原任务限时。最终视觉由当前模型审核，尚无独立第二审核器。', '',
            '| 任务 | 已完成/计划 | 成功 | 当前成功率 |', '|---|---:|---:|---:|']
    for r in rows:
        rate = f"{r['success_rate']:.1%}" if r['success_rate'] is not None else '未测'
        text.append(f"| {r['label']} | {r['completed']}/100 | {r['successes']} | {rate} |")
    text.extend(['', '未完成100回合的项目仅为阶段结果，不能当作完整100回合成功率。',
                 '启动失败和评价后中断另见summary.json与ledger.json；不伪造未执行的成绩。', ''])
    (STUDY/'REPORT.md').write_text('\n'.join(text))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['prepare', 'run', 'status', 'preflight'])
    parser.add_argument('--task', choices=[t for t, _, _ in TASKS])
    parser.add_argument('--index', type=int)
    args = parser.parse_args()
    if args.operation == 'prepare': result = prepare()
    elif args.operation == 'preflight': result = gpu_preflight()
    elif args.operation == 'status': result = status()
    else:
        if args.task is None or args.index is None: parser.error('run needs --task and --index')
        result = run(args.task, args.index)
    if result is not None: print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
