"""Isolated episode launcher, source snapshots and paired layout generation."""
import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import numpy as np
from cap.equipment import ROOT, add_pipette
from ablation.io import write_json, sha256, archive_depths
from recovery.run import verify_base

STUDY = ROOT/'results/cross_robot_20261111'
LAYOUTS = ROOT/'config/cross_robot_20261111_layouts.json'
TASKS = ['pick_up_the_tube', 'place_the_centrifuge_tube_on_the_balance']
ROBOTS = ['franka_panda', 'nero_gripper_d435', 'xarm7', 'ur5e']


def prepare():
    if LAYOUTS.exists(): return
    add_pipette()
    from Data.task_registry import get_task_preset
    from Data.DomainRandomization.sampling import sample_group_offsets
    rng = np.random.default_rng(20261111); rows = []
    for task in TASKS:
        config = get_task_preset(task).domain_randomization
        for split, count in [('dev', 2), ('direct', 10), ('adapted', 10)]:
            for i in range(count):
                rows.append({'id': f'{split}_{i:02}', 'split': split, 'task': task,
                    'group_offsets': sample_group_offsets(config, rng)})
    write_json(LAYOUTS, {'seed': 20261111, 'placements': rows,
        'pairing': 'Same recorded layout per task/condition across all three robots',
        'held_out': 'direct and adapted layouts are disjoint generated rows; dev never scored'})
    write_json(STUDY/'protocol.json', {'tasks': TASKS, 'robots': ROBOTS,
        'planned_formal_per_condition': 60, 'conditions': ['direct', 'adapted'],
        'max_grasp_attempts': 2, 'formal_original_timeouts_s': {TASKS[0]: 7, TASKS[1]: 10},
        'development_budget_s': 30, 'fixed_views': ['top', 'main'],
        'task_program_frozen_before_direct': True, 'target_grounding': 'Actual model-reviewed RGB + measured depth',
        'no_privileged_object_truth_to_controller': True,
        'unreachable_failures_in_denominator': True, 'placement_requires_release_and_stability': True,
        'model_context': 'One continuing Codex session; prior experiments visible. No claim of independent model-session sampling.',
        'installation_policy': 'Original robot registry base poses, fixed across all layouts; no per-layout remounting',
        'adaptation_policy': 'Only dev/adaptation evidence may change recipe; record source diff and time; freeze before adapted held-out tests'})


def run(args):
    if args.kind=='task' and not args.tool:
        raise ValueError('Task execution requires an explicit EE-to-TCP tool calibration; identity EE reference is calibration-only')
    if args.kind=='task' and args.motion_policy=='continuous' and not args.qualification:
        raise ValueError('Continuous task execution requires measured calibration --qualification; qualify a separate empty episode first')
    prepare(); add_pipette()
    from Data.task_registry import get_task_preset, get_task_timeout_seconds
    from cross_robot.robots import enable_experimental_robot
    enable_experimental_robot(args.robot,args.robot_spec)
    from Robot.robot_registry import get_robot_spec
    args.robot=get_robot_spec(args.robot).robot_id
    row = next(r for r in json.loads(LAYOUTS.read_text())['placements']
               if r['task'] == args.task and r['id'] == args.layout)
    budget = 30 if row['split'] == 'dev' else get_task_timeout_seconds(get_task_preset(args.task))
    study=Path(args.study).resolve() if args.study else STUDY
    if not study.is_relative_to(ROOT):raise ValueError('Study output must stay inside project')
    folder = study/args.task/args.robot/args.layout/args.attempt
    folder.mkdir(parents=True, exist_ok=False)
    base = verify_base()
    files = sorted(set(list(base)+[str(p.relative_to(ROOT)) for p in (ROOT/'cross_robot').glob('*.py')]))
    if args.tool: files.append(str(Path(args.tool).resolve().relative_to(ROOT)))
    if args.robot_spec:files.append(str(Path(args.robot_spec).resolve().relative_to(ROOT)))
    hashes = {p: sha256(ROOT/p) for p in files}
    for rel in files:
        target = folder/'source_snapshot'/rel; target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT/rel, target)
    write_json(folder/'source_manifest.json', {'task': args.task, 'robot': args.robot,
        'layout': args.layout, 'split': row['split'], 'files': hashes, 'frozen_v2': base,
        'layouts_sha256': sha256(LAYOUTS), 'budget_sim_s': budget,
        'episode_kind': args.kind, 'solver':args.solver, 'started_epoch': time.time()})
    manifest=json.loads((folder/'source_manifest.json').read_text())
    manifest.update(motion_policy=args.motion_policy,original_timeout_sim_s=get_task_timeout_seconds(get_task_preset(args.task)),
        qualification=str(Path(args.qualification).resolve()) if args.qualification else None)
    write_json(folder/'source_manifest.json',manifest)
    from ablation.run import preflight
    preflight(folder/'environment.json')
    env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONDONTWRITEBYTECODE='1',
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    cmd = ['/isaac-sim/python.sh', '-u', '-m', 'cross_robot.bridge', '--headless',
           '--run', str(folder), '--task', args.task, '--robot', args.robot,
           '--layout', args.layout, '--layouts', str(LAYOUTS), '--budget', str(budget)]
    if args.tool: cmd += ['--tool', str(Path(args.tool).resolve())]
    if args.robot_spec:cmd += ['--robot-spec',str(Path(args.robot_spec).resolve())]
    cmd += ['--solver',args.solver]
    cmd += ['--motion-policy',args.motion_policy]
    if args.qualification:cmd += ['--qualification',str(Path(args.qualification).resolve())]
    started = time.monotonic()
    with (folder/'simulator.log').open('w') as log:
        process = subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        write_json(folder/'process.json', {'pid': process.pid, 'started_epoch': time.time()})
        try:
            while not (folder/'ready.json').exists():
                if process.poll() is not None: raise RuntimeError('Simulator startup failed; inspect simulator.log')
                if time.monotonic()-started > 240: raise TimeoutError('Simulator startup exceeded 240s')
                time.sleep(.2)
            write_json(folder/'interactive_ready.json', {'pid': process.pid})
            print(json.dumps({'interactive_ready': str(folder), 'kind': args.kind, 'budget_sim_s': budget}), flush=True)
            while not (folder/'private/evaluation.json').exists():
                if process.poll() is not None: raise RuntimeError('Simulator terminated before finish')
                time.sleep(.2)
            result = json.loads((folder/'private/evaluation.json').read_text())
            result['original_evaluator_success'] = result['success']
            if (folder/'controller_error.json').exists():
                result.update(success=False, reason='controller_execution_error')
            if args.task==TASKS[0] and args.kind=='task':
                from cross_robot.verification import verify_grasp
                state=json.loads((folder/'controller_state.json').read_text()) if (folder/'controller_state.json').exists() else {}
                result=verify_grasp(result,state)
            if args.task == TASKS[1] and args.kind == 'task':
                proof = folder/'visual_placement.json'
                verified = json.loads(proof.read_text()).get('verdict') if proof.exists() else 'missing'
                result['visual_placement_verdict'] = verified
                if verified != 'released_and_stable': result.update(success=False, reason='release_stability_not_verified')
            result.update(task=args.task, robot=args.robot, split=row['split'], layout=args.layout,
                episode_kind=args.kind, scored=args.kind == 'task' and row['split'] != 'dev',
                wall_s=time.monotonic()-started, budget_sim_s=budget)
            result.update(motion_policy=args.motion_policy,original_timeout_sim_s=manifest['original_timeout_sim_s'],
                original_deadline_met=result['elapsed_sim_s']<=manifest['original_timeout_sim_s'])
            write_json(folder/'result.json', result)
            print(json.dumps(result), flush=True)
        except Exception as exc:
            write_json(folder/'infrastructure_error.json', {'error': str(exc), 'wall_s': time.monotonic()-started})
            raise
        finally:
            if process.poll() is None:
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    try: process.wait(timeout=8)
                    except subprocess.TimeoutExpired: os.killpg(process.pid, signal.SIGKILL); process.wait()
            archive_depths(folder)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--prepare', action='store_true')
    p.add_argument('--task', choices=TASKS); p.add_argument('--robot')
    p.add_argument('--layout', default='dev_00'); p.add_argument('--attempt', default='initial_00')
    p.add_argument('--tool'); p.add_argument('--kind', choices=['hardware', 'calibration', 'task'], default='task')
    p.add_argument('--solver', choices=['dls','limit_aware'], default='dls')
    p.add_argument('--robot-spec')
    p.add_argument('--motion-policy',choices=['legacy_wait','continuous'],default='continuous')
    p.add_argument('--qualification');p.add_argument('--study')
    args = p.parse_args()
    if args.prepare: prepare()
    elif not args.task or not args.robot: p.error('--task and --robot required')
    else: run(args)


if __name__ == '__main__': main()
