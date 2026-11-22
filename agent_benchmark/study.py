"""Independent 9-task study with per-task development gating.

Each task needs its own single-layout development success before its 100-episode
test batch. A success for one task never authorizes another task, and there is no
required global test total. The launcher intentionally waits for actual model image
review and interaction; it never synthesizes image judgments or repeats a
successful trajectory blindly.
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


STUDY = ROOT / 'results/agent_benchmark/frozen_code_test'
TASKS = [
    ('pick_up_the_tube', '抓取试管', 'tcp'),
    ('pick_up_the_pipette', '抓取并转移移液枪', 'legacy'),
    ('close_the_centrifuge_lid', '关闭离心机盖', 'legacy'),
    ('take_out_the_petri_dish', '从培养箱取出培养皿', 'legacy'),
    ('place_the_centrifuge_tube_on_the_balance', '离心管放电子天平', 'legacy'),
    ('take_the_centrifuge_tube_from_the_balance', '从电子天平取走离心管', 'legacy'),
    ('close_the_spectrophotometer', '关闭分光光度计盖', 'legacy'),
    ('place_the_pipette_on_the_pipette_stand', '移液枪放回架子', 'extended_tcp'),
    ('place_the_petri_dish', '培养皿放入培养箱', 'extended_tcp'),
]
QUALIFICATION = None


def stamp():
    return datetime.now(timezone.utc).isoformat()


def frozen_files():
    paths = []
    for directory in ['cap', 'ablation', 'modular', 'recovery', 'generalization', 'cross_robot', 'redevelopment', 'agent_benchmark']:
        paths.extend((ROOT/directory).glob('*.py'))
    paths.extend((ROOT/'config/cross_robot_tools').glob('franka_panda.json'))
    if QUALIFICATION is not None:
        paths.append(QUALIFICATION)
    return sorted(set(paths))


def make_layouts(seed=0, count=100, dev_seed=1):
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
    # Development layouts use their own stream so the frozen test layouts never move.
    dev_rng = np.random.default_rng(dev_seed)
    for task, _, _ in TASKS:
        config = get_task_preset(task).domain_randomization
        rows.append({'task': task, 'id': 'dev_0', 'split': 'dev',
                     'group_offsets': sample_group_offsets(config, dev_rng)})
    return {'seed': seed, 'dev_seed': dev_seed,
            'generator': 'numpy.default_rng, one stream, catalog order',
            'count_per_task': count, 'development_layout_per_task': 'dev_0', 'placements': rows,
            'policy_access': 'Offsets are evaluator/environment data, not controller targets.'}


def prepare():
    if STUDY.exists():
        verify_freeze()
        return status()
    add_pipette()
    from Data.task_registry import get_task_preset, get_task_timeout_seconds
    qualification_path = None
    if QUALIFICATION is not None:
        if not QUALIFICATION.is_file():
            raise FileNotFoundError('Requested qualification does not exist: '+str(QUALIFICATION))
        qualification_path = str(QUALIFICATION.relative_to(ROOT))
    layouts = make_layouts()
    # Task availability comes from the declared catalog and shared modules.
    STUDY.mkdir(parents=True, exist_ok=False)
    write_json(STUDY/'layouts.json', layouts)
    catalog = []
    for task, label, backend in TASKS:
        preset = get_task_preset(task)
        assert preset.robot_id == 'franka_panda'
        catalog.append({'task': task, 'label': label, 'backend': backend,
                        'robot': preset.robot_id, 'deadline_sim_s': get_task_timeout_seconds(preset)})
    write_json(STUDY/'protocol.json', {
        'created_at': stamp(), 'seed': 0, 'count_per_task': 100, 'per_task_test_episodes': 100,
        'agent': 'current interactive model session', 'exact_model_deployment_id': None,
        'knowledge_condition': 'existing modules and completed task recipes',
        'motion_qualification': qualification_path,
        'historical_results_visible': False,
        'memory_scope': 'Current agent experiment only; shared modules and recipes are the common baseline.',
        'phase': 'per_task_development_then_test', 'task_policy_changes_allowed': False,
        'development': {
            'mode': 'per_task_frozen_code',
            'layout_per_task': 'dev_0',
            'rounds': 'unlimited until the first success',
            'pass_rule': 'one success on the task development layout; each task is independent',
            'cross_task_rule': 'A development success for one task never authorizes testing another task.',
            'record': 'Every development round is kept under development/<task>/dev_0/, failures included.',
        },
        'max_grasp_attempts': 2, 'timing_condition': 'original task deadlines',
        'task_catalog': catalog,
        'exclusions': ['open_the_water_bath_lid', 'open_the_centrifuge_lid',
                       'place_the_conical_flask_on_the_orbital_shaker',
                       'grasp_erlenmeyer_flask_from_orbital_shaker', 'microscope_observation', 'beaker_tasks'],
        'scope_note': 'Nine declared tasks; each task needs its own development success before its own test batch. There is no required global test total, and untested tasks are reported as not tested.',
        'visual_review': 'Current model actually views images. No independent second reviewer is available; results are self_reviewed/provisional.',
        'fixed_views': ['top', 'main'],
        'observer_repositioning': 'Only completed Petri strategy may move its main observer using current RGB-D anchors.',
        'wrist': 'RGB only, if existing strategy needs it; all use must be logged.',
        'randomness': 'Layout RNG seed0; Python/NumPy/Torch initialization seed0. GPU physics not claimed bitwise deterministic.',
        'infrastructure': 'Pre-evaluation startup failures do not count toward100. After evaluation, interruption requires evidence and separate exclusion record.',
        'layout_manifest_sha256': sha256(STUDY/'layouts.json'),
    })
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
    write_json(STUDY/'ledger.json', {'created_at': stamp(), 'phase': 'per_task_development_then_test',
        'planned_per_task': 100, 'seed': 0,
        'tasks': {task: {'planned': 100,
                         'development': {'layout': 'dev_0', 'episodes': [], 'success': None},
                         'episodes': []} for task, _, _ in TASKS}})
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


def require_development(task, ledger=None):
    ledger = ledger if ledger is not None else json.loads((STUDY/'ledger.json').read_text())
    record = (ledger['tasks'].get(task) or {}).get('development') or {}
    success = record.get('success')
    if not success:
        raise ValueError('Task ' + task + ' has no development success; run develop --task ' + task + ' first')
    if success.get('study_freeze_sha256') != sha256(STUDY/'freeze.json'):
        raise ValueError('Development success for ' + task + ' belongs to a different freeze; redo develop --task ' + task)
    return success


def _launch(folder, task, layout, split, spec, qualification_path, on_running):
    source = json.loads((STUDY/'freeze.json').read_text())
    gpu = gpu_preflight()
    write_json(folder/'source_manifest.json', {
        'task': task, 'robot': 'franka_panda', 'split': split, 'layout': layout,
        'files': source['files'], 'motion_policy': 'continuous' if spec['backend'] != 'legacy' else 'frozen_v2',
        'backend': spec['backend'], 'seed': 0, 'episode_kind': 'task',
        'budget_sim_s': spec['deadline_sim_s'], 'original_timeout_sim_s': spec['deadline_sim_s'],
        'recovery_budget_sim_s': spec['deadline_sim_s'], 'max_attempts': 2,
        'study_freeze_sha256': sha256(STUDY/'freeze.json'), 'source_snapshot': str(STUDY/'source_snapshot'),
        'layouts_sha256': sha256(STUDY/'layouts.json'), 'gpu': gpu,
        'started_epoch': time.time(), 'true_agent_origin': 'current model session, deployment ID unavailable',
        'old_origin_field_note': 'Legacy helper may contain a historical Codex label; it is not authoritative model identity.'})
    env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONDONTWRITEBYTECODE='1',
               PYTHONHASHSEED='0', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    command = ['/isaac-sim/python.sh', '-u', '-m', 'agent_benchmark.bridge', '--headless',
        '--run', str(folder), '--task', task, '--layout', layout, '--layouts', str(STUDY/'layouts.json'),
        '--budget', str(spec['deadline_sim_s']), '--backend', spec['backend'], '--seed', '0',
        '--robot', 'franka_panda', '--solver', 'limit_aware', '--motion-policy', 'continuous',
        '--tool', str(ROOT/'config/cross_robot_tools/franka_panda.json')]
    if qualification_path:
        command += ['--qualification', str(ROOT/qualification_path)]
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
            on_running()
            print(json.dumps({'ready': str(folder), 'backend': spec['backend'], 'deadline_sim_s': spec['deadline_sim_s']}, ensure_ascii=False), flush=True)
            while not (folder/'private/evaluation.json').exists():
                if process.poll() is not None: raise RuntimeError('Simulator terminated before finish')
                time.sleep(.2)
            native = json.loads((folder/'private/evaluation.json').read_text())
            review = json.loads((folder/'final_review.json').read_text()) if (folder/'final_review.json').exists() else {}
            result = evaluate_result(native, review, task, spec['deadline_sim_s'])
            if (folder/'controller_error.json').exists():
                result.update(success=False, reason='controller_execution_error')
            result.update(task=task, layout=layout, robot='franka_panda', split=split, seed=0,
                          wall_s=time.monotonic()-started, finished_at=stamp(), budget_sim_s=spec['deadline_sim_s'])
            write_json(folder/'result.json', result)
            return result
        finally:
            if process and process.poll() is None:
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    try: process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL); process.wait()
            archive_depths(folder)


def run(task, index):
    verify_freeze()
    if task not in dict((t, b) for t, _, b in TASKS) or not 0 <= index < 100:
        raise ValueError('Only declared tasks and test indices0..99 are allowed')
    ledger = json.loads((STUDY/'ledger.json').read_text())
    require_development(task, ledger)
    layout = f'test_{index:03}'
    previous = [e for e in ledger['tasks'][task]['episodes'] if e['layout'] == layout]
    if any(e.get('counted', False) for e in previous):
        raise ValueError('Layout already started a scored episode; no silent repeat')
    if any(e['status'] in {'launching', 'running'} for e in previous):
        raise ValueError('An existing launch must be reconciled before retry')
    protocol = json.loads((STUDY/'protocol.json').read_text())
    spec = next(s for s in protocol['task_catalog'] if s['task'] == task)
    qualification_path = protocol.get('motion_qualification')
    folder = STUDY/'test'/task/layout/f'run_{len(previous):02}'
    folder.mkdir(parents=True, exist_ok=False)
    entry = {'layout': layout, 'run': str(folder.relative_to(ROOT)), 'status': 'launching',
             'counted': False, 'launch_at': stamp()}
    ledger['tasks'][task]['episodes'].append(entry); write_json(STUDY/'ledger.json', ledger)

    def on_running():
        entry.update(status='running', counted=True, evaluation_started_at=stamp())
        write_json(STUDY/'ledger.json', ledger)

    try:
        result = _launch(folder, task, layout, 'test', spec, qualification_path, on_running)
        entry.update(status='completed', success=result['success'], reason=result['reason'],
                     elapsed_sim_s=result['elapsed_sim_s'], finished_at=stamp())
        write_json(STUDY/'ledger.json', ledger)
        print(json.dumps(result, ensure_ascii=False), flush=True)
        status()
    except Exception as exc:
        entry.update(status='interrupted_after_evaluation' if entry['counted'] else 'startup_failed',
                     error=str(exc), stopped_at=stamp())
        write_json(folder/'infrastructure_error.json', entry)
        write_json(STUDY/'ledger.json', ledger)
        status()
        raise


def develop(task):
    verify_freeze()
    if task not in dict((t, b) for t, _, b in TASKS):
        raise ValueError('Only declared tasks may be developed')
    ledger = json.loads((STUDY/'ledger.json').read_text())
    if 'development' not in ledger['tasks'][task]:
        raise ValueError('This study has no development record; create a new study with prepare')
    record = ledger['tasks'][task]['development']
    if record.get('success'):
        raise ValueError('Task ' + task + ' already has a development success; run its test batch')
    protocol = json.loads((STUDY/'protocol.json').read_text())
    spec = next(s for s in protocol['task_catalog'] if s['task'] == task)
    qualification_path = protocol.get('motion_qualification')
    folder = STUDY/'development'/task/record['layout']/f'run_{len(record["episodes"]):02}'
    folder.mkdir(parents=True, exist_ok=False)
    entry = {'layout': record['layout'], 'run': str(folder.relative_to(ROOT)), 'status': 'launching',
             'counted': False, 'launch_at': stamp()}
    record['episodes'].append(entry); write_json(STUDY/'ledger.json', ledger)

    def on_running():
        entry.update(status='running', counted=True, evaluation_started_at=stamp())
        write_json(STUDY/'ledger.json', ledger)

    try:
        result = _launch(folder, task, record['layout'], 'dev', spec, qualification_path, on_running)
        entry.update(status='completed', success=result['success'], reason=result['reason'],
                     elapsed_sim_s=result['elapsed_sim_s'], finished_at=stamp())
        if result['success'] and record.get('success') is None:
            record['success'] = {'run': str(folder.relative_to(ROOT)), 'finished_at': stamp(),
                                 'study_freeze_sha256': sha256(STUDY/'freeze.json'),
                                 'source_manifest_sha256': sha256(folder/'source_manifest.json')}
        write_json(STUDY/'ledger.json', ledger)
        print(json.dumps(result, ensure_ascii=False), flush=True)
        status()
        return result
    except Exception as exc:
        entry.update(status='interrupted_after_evaluation' if entry['counted'] else 'startup_failed',
                     error=str(exc), stopped_at=stamp())
        write_json(folder/'infrastructure_error.json', entry)
        write_json(STUDY/'ledger.json', ledger)
        status()
        raise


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
        development = ledger['tasks'][task].get('development') or {}
        dev_episodes = development.get('episodes', [])
        dev_finished = [e for e in dev_episodes if e['status'] == 'completed']
        rows.append({'task': task, 'label': label, 'planned_test_episodes': 100,
                     'development': {'layout': development.get('layout', 'dev_0'),
                                     'rounds': len(dev_episodes),
                                     'completed_rounds': len(dev_finished),
                                     'failures': sum(not e.get('success') for e in dev_finished),
                                     'success': development.get('success')},
                     'tested': bool(episodes), 'completed': len(finished),
                     'successes': successes, 'success_rate': successes/len(finished) if finished else None,
                     'wilson_95': wilson(successes, len(finished)),
                     'started_task_episodes': sum(bool(e.get('counted')) for e in episodes),
                     'startup_failures': sum(e['status'] == 'startup_failed' for e in episodes),
                     'interrupted_after_evaluation': sum(e['status'] == 'interrupted_after_evaluation' for e in episodes)})
    summary = {'updated_at': stamp(), 'seed': 0,
               'plan': {'per_task_test_episodes': 100, 'independent_tasks': len(TASKS),
                        'note': 'Each task is an independent batch gated by its own development success. '
                                'There is no required global test total; untested tasks are reported as not tested.'},
               'tasks': rows, 'tested_tasks': sum(r['tested'] for r in rows),
               'development_succeeded_tasks': sum(bool(r['development']['success']) for r in rows),
               'completed': sum(r['completed'] for r in rows),
               'review_status': 'self_reviewed_provisional'}
    write_json(STUDY/'summary.json', summary)
    text = ['# 当前模型：每任务 100 回合、种子 0（各任务独立）', '',
            '每个任务先在自己的 dev_0 布局开发到首次成功，该任务才允许进入测试；任务之间互不放行。没有全局 900 回合的承诺，未测任务记为未测。', '',
            '| 任务 | 开发 | 已完成/计划 | 成功 | 当前成功率 |', '|---|---|---:|---:|---:|']
    for r in rows:
        rate = f"{r['success_rate']:.1%}" if r['success_rate'] is not None else '未测'
        dev = '成功' if r['development']['success'] else ('未成功' if r['development']['completed_rounds'] else '未开始')
        dev += f"（{r['development']['rounds']} 轮）"
        text.append(f"| {r['label']} | {dev} | {r['completed']}/100 | {r['successes']} | {rate} |")
    text.extend(['', '未完成100回合的项目仅为阶段结果，不能当作完整100回合成功率。',
                 '启动失败和评价后中断另见summary.json与ledger.json；不伪造未执行的成绩。', ''])
    (STUDY/'REPORT.md').write_text('\n'.join(text))
    return summary


def main():
    global STUDY, QUALIFICATION
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['prepare', 'develop', 'run', 'status', 'preflight'])
    parser.add_argument('--task', choices=[t for t, _, _ in TASKS])
    parser.add_argument('--index', type=int)
    parser.add_argument('--study', type=Path, default=STUDY,
                        help='Independent output directory for this agent and experiment')
    parser.add_argument('--qualification', type=Path, default=QUALIFICATION,
                        help='Optional motion qualification generated in the reproducer environment')
    args = parser.parse_args()
    STUDY = args.study.resolve()
    QUALIFICATION = args.qualification.resolve() if args.qualification else None
    if args.operation == 'prepare': result = prepare()
    elif args.operation == 'preflight': result = gpu_preflight()
    elif args.operation == 'status': result = status()
    elif args.operation == 'develop':
        if args.task is None: parser.error('develop needs --task')
        result = develop(args.task)
    else:
        if args.task is None or args.index is None: parser.error('run needs --task and --index')
        result = run(args.task, args.index)
    if result is not None: print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
