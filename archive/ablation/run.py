"""Reproducible paired camera ablations. No old source/config/result is replaced."""
import argparse
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import time
from cap.client import RobotAPI
from cap.equipment import ROOT, add_pipette, inventory
from ablation.io import write_json, sha256, archive_depths

LAYOUTS = ROOT / 'config/multiview_layouts_20261106.json'
MODES = ['legacy_top', 'top', 'main', 'top_main']


def inside(path):
    path = Path(path).resolve()
    if not path.is_relative_to(ROOT):
        raise ValueError('Output must stay under Coding Agent')
    return path


def prepare():
    import numpy as np
    add_pipette()
    from Data.DomainRandomization.task_configs import TASK_DOMAIN_RANDOMIZATION_CONFIGS
    from Data.DomainRandomization.sampling import sample_group_offsets
    if LAYOUTS.exists():
        raise FileExistsError('Refusing to overwrite placements')
    old = json.loads((ROOT / 'config/layouts.json').read_text())['placements']
    previous = [np.array(p['group_offsets']['tube_and_rack']) for p in old]
    rng = np.random.default_rng(20261106)
    config = TASK_DOMAIN_RANDOMIZATION_CONFIGS['pick_up_the_tube']
    placements = []
    for split, count in [('dev', 4), ('test', 20)]:
        for i in range(count):
            for _ in range(10000):
                offsets = sample_group_offsets(config, rng)
                xyz = np.array(offsets['tube_and_rack'])
                if min(np.linalg.norm(xyz-p) for p in previous) >= .01:
                    break
            else:
                raise RuntimeError('Cannot sample separated placements')
            previous.append(xyz)
            placements.append({'id': f'{split}_{i:02}', 'split': split, 'group_offsets': offsets})
    for key in ['test_00', 'test_08']:
        row = next(p for p in old if p['id'] == key)
        placements.append({**row, 'id': 'regression_' + key, 'split': 'regression', 'historical_id': key})
    write_json(LAYOUTS, {'seed': 20261106, 'task': 'pick_up_the_tube',
                        'minimum_separation_from_old_and_each_other_m': .01, 'placements': placements})
    write_json(ROOT / 'results/multiview_pipette_before.json', inventory())
    print('Prepared 4 new development, 20 unseen test, 2 historical regression layouts')


def host_files():
    paths = [ROOT/'ablation/bridge.py', ROOT/'ablation/run.py', ROOT/'ablation/io.py',
             ROOT/'cap/equipment.py', ROOT/'cap/geometry.py', ROOT/'cap/client.py']
    return {str(p.relative_to(ROOT)): sha256(p) for p in paths}


def freeze(name):
    folder = inside(ROOT / 'releases' / name)
    folder.mkdir(exist_ok=False)
    (folder / 'ablation').mkdir()
    (folder / 'cap').mkdir()
    for module in ['__init__.py', 'perception.py', 'policy.py', 'io.py']:
        shutil.copy2(ROOT/'ablation'/module, folder/'ablation'/module)
    for module in ['__init__.py', 'geometry.py', 'client.py', 'vision.py']:
        shutil.copy2(ROOT/'cap'/module, folder/'cap'/module)
    files = {str(p.relative_to(folder)): sha256(p) for p in folder.rglob('*.py')}
    manifest = {'files': files, 'host_files': host_files(), 'layouts_sha256': sha256(LAYOUTS),
                'modes': MODES, 'model': 'same current Coding Agent session; deployment ID unavailable',
                'model_weights_updated': False, 'test_layouts': 20,
                'primary_contrast': ['top', 'top_main'],
                'secondary_contrasts': [['legacy_top', 'top'], ['main', 'top_main']],
                'motion_program_shared': True, 'task_retries_per_episode': 0,
                'recording': 'All three cameras logged; perception is explicitly restricted to assigned views.',
                'depth_retention': 'Lossless gzip with raw SHA256; load_depth resolves original .npy paths.'}
    write_json(folder/'manifest.json', manifest)
    print(folder)


def verify(name):
    folder = inside(ROOT/'releases'/name)
    manifest = json.loads((folder/'manifest.json').read_text())
    actual = {str(p.relative_to(folder)): sha256(p) for p in folder.rglob('*.py')}
    if actual != manifest['files'] or host_files() != manifest['host_files'] or sha256(LAYOUTS) != manifest['layouts_sha256']:
        raise ValueError('Frozen code/controller/layout changed; create a new release before testing')
    return folder, manifest


def preflight(output):
    import torch
    gpu = subprocess.run(['nvidia-smi', '--query-gpu=name,driver_version,memory.total', '--format=csv,noheader'],
                         capture_output=True, text=True)
    result = {'cuda_available': torch.cuda.is_available(), 'cuda_device_count': torch.cuda.device_count(),
              'torch': torch.__version__, 'python': sys.version, 'platform': platform.platform(),
              'gpu': gpu.stdout.strip(), 'gpu_error': gpu.stderr.strip()}
    write_json(output, result)
    if not result['cuda_available']:
        raise RuntimeError('No CUDA GPU: actual Isaac simulation cannot run')
    return result


def episode(release, mode, layout, tag):
    folder, manifest = verify(release)
    if mode not in manifest['modes']:
        raise ValueError('Unknown camera condition')
    rows = json.loads(LAYOUTS.read_text())['placements']
    if not any(p['id'] == layout for p in rows):
        raise ValueError('Unknown layout')
    run = inside(ROOT/'results'/tag/mode/layout)
    run.mkdir(parents=True, exist_ok=False)
    preflight(run/'environment.json')
    start = time.monotonic()
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONPATH=str(ROOT))
    log = (run/'simulator.log').open('w')
    server = subprocess.Popen(['/isaac-sim/python.sh', '-u', '-m', 'ablation.bridge', '--headless',
        '--run', str(run), '--layout', layout, '--layouts', str(LAYOUTS)],
        cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    result = None
    try:
        deadline = start + 180
        while not (run/'ready.json').exists():
            if server.poll() is not None:
                raise RuntimeError(f'Simulator exited: {server.returncode}')
            if time.monotonic() > deadline:
                raise TimeoutError('Simulator startup timeout')
            time.sleep(.1)
        api = RobotAPI(run)
        api.call('start_evaluation')
        penv = dict(os.environ, CAP_EXCHANGE=str(run), CAP_VIEW_MODE=mode, PYTHONPATH=str(folder),
                    PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
        policy_start = time.monotonic()
        with (run/'policy.log').open('w') as plog:
            process = subprocess.run(['/isaac-sim/python.sh', '-u', '-m', 'ablation.policy'], cwd=folder,
                                     env=penv, stdout=plog, stderr=subprocess.STDOUT, timeout=240)
        if not (run/'private/evaluation.json').exists():
            api.finish()
        result = json.loads((run/'private/evaluation.json').read_text())
        result['evaluator_success_before_policy_exit_check'] = result['success']
        if process.returncode:
            result.update(success=False, reason='policy_execution_error')
        result.update(release=release, mode=mode, layout=layout, retries=0, policy_returncode=process.returncode,
                      wall_seconds=time.monotonic()-start, policy_wall_seconds=time.monotonic()-policy_start,
                      manifest_sha256=sha256(folder/'manifest.json'))
        write_json(run/'result.json', result)
    except Exception as exc:
        write_json(run/'infrastructure_error.json', {'error': str(exc), 'wall_seconds': time.monotonic()-start})
        raise
    finally:
        if server.poll() is None:
            if not (run/'private/evaluation.json').exists():
                try:
                    RobotAPI(run, timeout=3).finish()
                except Exception:
                    pass
            try:
                server.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGTERM)
                try:
                    server.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGKILL)
                    server.wait()
        log.close()
        archive_depths(run)
    return result


def compare(release, tag):
    folder, manifest = verify(release)
    test = [p['id'] for p in json.loads(LAYOUTS.read_text())['placements'] if p['split'] == 'test']
    results = []
    for i, layout in enumerate(test):
        order = MODES[i % len(MODES):] + MODES[:i % len(MODES)]
        for mode in order:
            existing = ROOT/'results'/tag/mode/layout/'result.json'
            if existing.exists():
                row = json.loads(existing.read_text())
                if row['manifest_sha256'] != sha256(folder/'manifest.json'):
                    raise ValueError('Stored result belongs to another release')
                archive_depths(existing.parent)
            else:
                row = episode(release, mode, layout, tag)
            results.append(row)
            write_json(ROOT/'results'/tag/'paired_results.json', results)
            print(json.dumps({k: row[k] for k in ['mode', 'layout', 'success', 'reason']}), flush=True)
    summary = {mode: {'successes': sum(r['success'] for r in results if r['mode'] == mode),
                    'episodes': len(test), 'retries': 0,
                    'policy_wall_seconds': sum(r['policy_wall_seconds'] for r in results if r['mode'] == mode),
                    'simulation_seconds': sum(r['elapsed_sim_s'] for r in results if r['mode'] == mode)} for mode in MODES}
    write_json(ROOT/'results'/tag/'summary.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('prepare')
    p = sub.add_parser('freeze'); p.add_argument('name')
    p = sub.add_parser('dev'); p.add_argument('release'); p.add_argument('--mode', choices=MODES, required=True)
    p.add_argument('--layout', default='dev_00'); p.add_argument('--tag', required=True)
    p = sub.add_parser('compare'); p.add_argument('release'); p.add_argument('--tag', required=True)
    args = parser.parse_args()
    if args.command == 'prepare':
        prepare()
    elif args.command == 'freeze':
        freeze(args.name)
    elif args.command == 'dev':
        split = next(p['split'] for p in json.loads(LAYOUTS.read_text())['placements'] if p['id'] == args.layout)
        if split == 'test':
            raise ValueError('Use compare for held-out layouts; do not tune on test')
        result = episode(args.release, args.mode, args.layout, args.tag)
        print(json.dumps({k: v for k, v in result.items() if k != 'metrics'}, indent=2))
    else:
        print(json.dumps(compare(args.release, args.tag), indent=2))


if __name__ == '__main__':
    main()
