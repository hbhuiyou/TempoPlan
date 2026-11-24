"""Prepare and run independent Pipette task experiments with the existing bridges."""

import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from ablation.io import archive_depths
from cap.equipment import ROOT, add_pipette
from pipette_tasks import TASKS
from robot_base import records
from robot_base.experiment import Experiment, ExperimentSpec
from robot_base.io import sha256, write_json
from robot_base.report import write_task_report

from .evidence import archive_episode, read_json, required_verdict


DEFAULT_STUDY = ROOT / 'results/agent_benchmark/pipette_tasks'
ISAAC_PYTHON = os.environ.get('ISAAC_SIM_PYTHON', '/isaac-sim/python.sh')
TASK_IDS = tuple(task for task, _, _ in TASKS)
TEST_COUNT = 100


def frozen_files():
    directories = ('cap', 'ablation', 'modular', 'recovery', 'generalization', 'cross_robot',
                   'redevelopment', 'agent_benchmark', 'robot_base', 'pipette_tasks')
    paths = [path for directory in directories for path in (ROOT / directory).rglob('*.py')]
    paths.extend(ROOT / name for name in (
        'config/cross_robot_tools/franka_panda.json', 'AGENTS.md', 'README.md',
        'docs/agent_benchmark/PROMPT.md', 'docs/agent_benchmark/START_HERE.md',
        'docs/agent_benchmark/MODULES.md', 'docs/agent_benchmark/EVALUATION.md',
    ))
    paths.extend((ROOT / 'pipette_tasks').rglob('*.md'))
    return sorted(paths)


def make_layouts(seed=0, count=TEST_COUNT, dev_seed=1):
    import numpy as np
    add_pipette()
    from Data.task_registry import get_task_preset
    from Data.DomainRandomization.sampling import sample_group_offsets

    rng = np.random.default_rng(seed)
    rows = []
    for task in TASK_IDS:
        config = get_task_preset(task).domain_randomization
        if any(group.surface_placement is not None for group in config.translation_groups):
            raise ValueError('Surface-constrained tasks need a declared surface sampler')
        for index in range(count):
            rows.append({'task': task, 'id': f'test_{index:03}', 'split': 'test',
                         'group_offsets': sample_group_offsets(config, rng)})
    dev_rng = np.random.default_rng(dev_seed)
    for task in TASK_IDS:
        config = get_task_preset(task).domain_randomization
        rows.append({'task': task, 'id': 'dev_0', 'split': 'dev',
                     'group_offsets': sample_group_offsets(config, dev_rng)})
    return {'seed': seed, 'dev_seed': dev_seed, 'count_per_task': count, 'placements': rows,
            'generator': 'numpy.default_rng, one stream, catalog order',
            'policy_access': 'Offsets are environment data, not controller targets.'}


def prepare(directory, model, qualification=None):
    if directory.exists():
        manifest = verify_preparation(directory)
        definition = manifest['definitions'][TASK_IDS[0]]
        if model is not None and model != definition['spec']['condition']['model']:
            raise ValueError('Prepared model differs; create an independent study')
        if qualification is not None and str(qualification.resolve()) != definition['qualification']:
            raise ValueError('Prepared qualification differs; create an independent study')
        return
    if not model or not model.strip():
        raise ValueError('Declare the model and deployment configuration with --model')
    add_pipette()
    from Data.task_registry import get_task_preset, get_task_timeout_seconds

    layouts = make_layouts()
    sources = frozen_files()
    if qualification is not None:
        qualification = qualification.resolve(strict=True)
        qualification.relative_to(ROOT)
        sources.append(qualification)
    catalog = []
    for task, label, backend in TASKS:
        preset = get_task_preset(task)
        if preset.robot_id != 'franka_panda':
            raise ValueError(f'Unexpected robot for {task}: {preset.robot_id}')
        catalog.append(dict(task=task, label=label, backend=backend,
                            deadline_sim_s=get_task_timeout_seconds(preset)))

    directory.mkdir(parents=True, exist_ok=False)
    write_json(directory / 'layouts.json', layouts)
    layouts_digest = sha256(directory / 'layouts.json')
    source_hashes = {}
    for source in sorted(set(sources)):
        name = source.relative_to(ROOT).as_posix()
        snapshot = directory / 'source_snapshot' / name
        snapshot.parent.mkdir(parents=True, exist_ok=True)
        source_hashes[name] = sha256(source)
        shutil.copyfile(source, snapshot)
        if sha256(snapshot) != source_hashes[name]:
            raise ValueError(f'Source changed while copying: {name}')

    definitions = {}
    for item in catalog:
        task = item['task']
        experiment_dir = directory / task
        experiment_dir.mkdir()
        spec = ExperimentSpec(
            development_layouts=('dev_0',), test_layouts=tuple(f'test_{i:03}' for i in range(TEST_COUNT)),
            original_deadline_s=item['deadline_sim_s'], required_verdict=required_verdict(task),
            max_unscored_retries=1, require_gripper=task != 'close_the_centrifuge_lid',
            test_review_source='self_reviewed',
            condition={**item, 'model': model, 'robot': 'franka_panda', 'seed': 0,
                       'solver': 'limit_aware', 'tcp_motion_policy': 'continuous',
                       'legacy_motion_policy': 'frozen_v2' if item['backend'] == 'legacy' else None,
                       'max_grasp_attempts': 2, 'historical_results_visible': False,
                       'decision_policy': 'Current observations, documented task modules and online parameters',
                       'layouts_sha256': layouts_digest},
        )
        definition = {'spec': asdict(spec), 'qualification': str(qualification) if qualification else None}
        definitions[task] = definition
        write_json(experiment_dir / 'experiment.json', {**definition, 'development_started_epoch': None})
        write_json(experiment_dir / 'pauses.json', [])

    write_json(directory / 'prepared.json', {'sources': source_hashes, 'definitions': definitions,
               'layouts_sha256': layouts_digest})
    for item in catalog:
        task_status(Experiment(directory / item['task'], ROOT), item['task'], item['label'], publish=True)


def verify_preparation(directory):
    manifest = read_json(directory / 'prepared.json')
    for name, digest in manifest['sources'].items():
        if sha256(ROOT / name) != digest or sha256(directory / 'source_snapshot' / name) != digest:
            raise ValueError(f'Prepared source changed: {name}')
    if sha256(directory / 'layouts.json') != manifest['layouts_sha256']:
        raise ValueError('Prepared layouts changed')
    return manifest


def gpu_preflight(directory):
    program = ('import json,torch; '
               'print(json.dumps({"cuda":torch.cuda.is_available(),"count":torch.cuda.device_count(),'
               '"gpu":torch.cuda.get_device_name(0) if torch.cuda.is_available() else None}))')
    process = subprocess.run([ISAAC_PYTHON, '-c', program], capture_output=True, text=True, timeout=60)
    lines = [line for line in process.stdout.splitlines() if line.startswith('{')]
    if process.returncode or not lines:
        raise RuntimeError('CUDA preflight could not execute: ' + process.stderr[-1000:])
    result = json.loads(lines[-1])
    write_json(directory / 'preflight' / f'{time.time_ns()}.json', result)
    if not result['cuda'] or result['count'] < 1:
        raise RuntimeError('CUDA/GPU unavailable; no task episode started or counted')
    return result


def launch(folder, directory, condition, layout, deadline, qualification, on_running):
    from cap.client import RobotAPI

    env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONDONTWRITEBYTECODE='1',
               PYTHONHASHSEED='0', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    command = [ISAAC_PYTHON, '-u', '-m', 'agent_benchmark.bridge', '--headless',
               '--run', str(folder), '--task', condition['task'], '--layout', layout,
               '--layouts', str(directory / 'layouts.json'), '--budget', str(deadline),
               '--backend', condition['backend'], '--seed', str(condition['seed']),
               '--robot', condition['robot'], '--solver', condition['solver'],
               '--motion-policy', condition['tcp_motion_policy'],
               '--tool', str(ROOT / 'config/cross_robot_tools/franka_panda.json')]
    if qualification:
        command += ['--qualification', qualification]

    with (folder / 'simulator.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            write_json(folder / 'process.json', {'pid': process.pid, 'command': command})
            deadline_wall = time.monotonic() + 240
            while not (folder / 'ready.json').exists():
                if process.poll() is not None:
                    raise RuntimeError('Simulator startup failed; inspect simulator.log')
                if time.monotonic() >= deadline_wall:
                    raise TimeoutError('Simulator startup exceeded 240 s')
                time.sleep(.2)
            RobotAPI(folder).call('start_evaluation')
            on_running()
            print(json.dumps({'ready': str(folder), 'backend': condition['backend'],
                              'deadline_sim_s': deadline}), flush=True)
            while not (folder / 'private/evaluation.json').exists():
                if process.poll() is not None:
                    raise RuntimeError('Simulator terminated before finish')
                time.sleep(.2)
        finally:
            if process.poll() is None:
                if not (folder / 'private/evaluation.json').exists():
                    os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


def verify_success(experiment, manifest):
    verified = records.require_success(experiment.directory)
    frozen = read_json(Path(verified['freeze']))
    if frozen['sources'] != manifest['sources']:
        raise ValueError('First success belongs to different prepared sources')
    episode_path = Path(verified['episode'])
    episode = read_json(episode_path)
    native = episode_path.parent / 'private/evaluation.json'
    if sha256(native) != episode['evaluator']['sha256'] or read_json(native)['success'] is not True:
        raise ValueError('Pipette native evaluator evidence changed')
    if sha256(episode_path.parent / 'trace.jsonl') != episode['trace_sha256']:
        raise ValueError('Pipette bridge trace changed')
    if sha256(episode_path.parent / 'final_review.json') != episode['visual_review']['sha256']:
        raise ValueError('Pipette final visual review changed')
    return verified


def seal_success(experiment, episode, manifest):
    freeze_path = experiment.directory / 'freeze.json'
    if not freeze_path.exists():
        write_json(freeze_path, dict(first_success=episode['run'],
                   definition_sha256=episode['definition_sha256'], sources=episode['source_hashes'],
                   policy=episode['policy'], frozen_epoch=time.time()))
    return verify_success(experiment, manifest)


def task_status(experiment, task, label, *, publish=False):
    definition = read_json(experiment.directory / 'experiment.json')
    episodes = experiment.episodes()
    if definition['development_started_epoch'] is None:
        summary = dict(planned_tests=TEST_COUNT, scored_tests=0, incomplete_tests=TEST_COUNT,
                       development_rounds=0, first_success=None, successes=0, success_rate=None)
    else:
        summary = experiment.summary(detail=True, episodes=episodes)
    if publish:
        write_json(experiment.directory / 'summary.json', summary)
        write_task_report(experiment, task_id=task, label=label, summary=summary, episodes=episodes,
                          evidence=('experiment.json', 'freeze.json', 'summary.json', 'episodes/',
                                    '../prepared.json', '../layouts.json'))
    return summary


def run(directory, task, phase, index=None):
    experiment = Experiment(directory / task, ROOT)
    definition_file = experiment.directory / 'experiment.json'
    with experiment._lock():
        manifest = verify_preparation(directory)
        definition = read_json(definition_file)
        if {key: definition[key] for key in ('spec', 'qualification')} != manifest['definitions'][task]:
            raise ValueError('Prepared experiment conditions changed')
        spec = definition['spec']
        condition = spec['condition']
        deadline = spec['original_deadline_s']
        all_episodes = experiment.episodes()
        if any(row['status'] == 'running' for row in all_episodes):
            raise ValueError('An existing attempt must finish or be reconciled before starting another')

        if phase == 'test':
            verify_success(experiment, manifest)
            layout = spec['test_layouts'][index]
        else:
            layout = spec['development_layouts'][0]
            first = experiment._first_success(all_episodes)
            if first:
                verified = seal_success(experiment, first, manifest)
                task_status(experiment, task, condition['label'], publish=True)
                return verified
            pauses = read_json(experiment.directory / 'pauses.json')
            if pauses and pauses[-1]['end'] is None:
                raise ValueError('Resume task development before running a new attempt')
            if definition['development_started_epoch'] is None:
                definition['development_started_epoch'] = time.time()
                write_json(definition_file, definition)

        previous = [row for row in all_episodes if row['phase'] == phase and row['layout_id'] == layout]
        if phase == 'test':
            if any(row['evaluation_started'] for row in previous):
                raise ValueError('This formal layout already started evaluation')
            if len(previous) > spec['max_unscored_retries']:
                raise ValueError('This formal layout has exhausted its pre-evaluation retry budget')
        gpu = gpu_preflight(directory)
        attempt = f'episodes/{phase}/{layout}/attempt_{len(previous):03}'
        folder = experiment.directory / attempt
        folder.mkdir(parents=True, exist_ok=False)
        started = time.monotonic()
        episode = dict(schema_version=records.RECORD_SCHEMA_VERSION, run=attempt, phase=phase,
                       status='running', layout_id=layout, evaluation_started=False,
                       started_epoch=time.time(), definition_sha256=sha256(definition_file),
                       source_hashes=manifest['sources'], policy=condition, gpu=gpu)
        episode_file = folder / 'episode.json'
        write_json(episode_file, episode)
        write_json(folder / 'source_manifest.json', {
            'task': task, 'layout': layout, 'split': 'dev' if phase == 'development' else 'test',
            'backend': condition['backend'], 'robot': condition['robot'], 'seed': condition['seed'],
            'motion_policy': condition['legacy_motion_policy'] or condition['tcp_motion_policy'],
            'budget_sim_s': deadline, 'original_timeout_sim_s': deadline, 'recovery_budget_sim_s': deadline,
            'max_attempts': condition['max_grasp_attempts'], 'files': manifest['sources'],
            'source_snapshot': str(directory / 'source_snapshot'), 'layouts_sha256': manifest['layouts_sha256'],
            'model': condition['model'], 'gpu': gpu,
        })

        def on_running():
            episode.update(evaluation_started=True, evaluation_started_epoch=time.time())
            write_json(episode_file, episode)

        try:
            launch(folder, directory, condition, layout, deadline, definition['qualification'], on_running)
            try:
                archive_depths(folder)
                episode.update(archive_episode(folder, task, deadline))
                verify_preparation(directory)
                if sha256(definition_file) != episode['definition_sha256']:
                    raise ValueError('Experiment definition changed during execution')
            except (OSError, ValueError, KeyError) as exc:
                episode.update(status='infrastructure_error', failure_category='evidence_archive', reason=str(exc))
                raise
        except (Exception, KeyboardInterrupt) as exc:
            if episode['status'] == 'running':
                category = 'interrupted' if episode['evaluation_started'] else 'infrastructure_before_start'
                episode.update(status='infrastructure_error', failure_category=category, reason=str(exc))
            raise
        finally:
            episode.update(finished_epoch=time.time(), wall_s=time.monotonic() - started)
            write_json(episode_file, episode)
            if phase == 'development' and records.is_successful(episode):
                seal_success(experiment, episode, manifest)
            task_status(experiment, task, condition['label'], publish=True)

        return episode['score']


def main(task=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['prepare', 'develop', 'run', 'status', 'preflight',
                                               'pause', 'resume', 'interrupt'])
    if task is None:
        parser.add_argument('--task', choices=TASK_IDS)
    parser.add_argument('--index', type=int)
    parser.add_argument('--study', type=Path, default=DEFAULT_STUDY)
    parser.add_argument('--qualification', type=Path)
    parser.add_argument('--model')
    parser.add_argument('--reason')
    args = parser.parse_args()
    task = task or args.task
    directory = args.study.resolve()
    if not directory.is_relative_to(ROOT) or directory == ROOT:
        parser.error('--study must name an independent output directory inside the project')
    if args.operation == 'prepare':
        prepare(directory, args.model, args.qualification)
    if args.operation in {'prepare', 'status'}:
        result = {name: task_status(Experiment(directory / name, ROOT), name, label)
                  for name, label, _ in TASKS if task in (None, name)}
    elif args.operation == 'preflight':
        result = gpu_preflight(directory)
    else:
        if not task:
            parser.error(f'{args.operation} needs --task')
        if args.operation == 'run' and (args.index is None or not 0 <= args.index < TEST_COUNT):
            parser.error(f'run needs a test index from 0 to {TEST_COUNT - 1}')
        if args.operation in {'develop', 'run'}:
            result = run(directory, task, 'test' if args.operation == 'run' else 'development', args.index)
        else:
            experiment = Experiment(directory / task, ROOT)
            if args.operation == 'pause':
                if read_json(experiment.directory / 'experiment.json')['development_started_epoch'] is None:
                    parser.error('Development has not started')
                experiment.pause_development(args.reason or '')
            elif args.operation == 'resume':
                experiment.resume_development()
            else:
                if args.index is not None and not 0 <= args.index < TEST_COUNT:
                    parser.error(f'Expected a test index from 0 to {TEST_COUNT - 1}')
                phase, layout = ('development', 'dev_0') if args.index is None else ('test', f'test_{args.index:03}')
                experiment.record_interruption(phase, layout, args.reason or '')
            result = task_status(experiment, task, next(label for name, label, _ in TASKS if name == task))
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
