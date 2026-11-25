"""Freeze generated programs and run paired, fresh-simulation evaluations."""
import argparse
import hashlib
import json
import os
import signal
from pathlib import Path
import shutil
import subprocess
import sys
import time

from cap.client import RobotAPI
from cap.equipment import ROOT, inventory, write_json


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def lock(name, policy, model):
    folder = ROOT / 'releases' / name
    if folder.exists():
        raise FileExistsError(folder)
    folder.mkdir(parents=True)
    (folder / 'cap').mkdir()
    for filename in ['__init__.py', 'client.py', 'geometry.py', 'vision.py']:
        shutil.copy2(ROOT / 'cap' / filename, folder / 'cap' / filename)
    shutil.copy2(policy, folder / 'policy.py')
    files = {str(p.relative_to(folder)): digest(p) for p in sorted(folder.rglob('*.py'))}
    manifest = {'model': model, 'files': files, 'layout_sha256': digest(ROOT / 'config/layouts.json'),
                'controller_sha256': digest(ROOT / 'cap/bridge.py'),
                'model_weights_updated': False,
                'note': 'Model label is declared session provenance; exact backend deployment ID is not exposed.'}
    write_json(folder / 'manifest.json', manifest)
    return folder


def verify_release(name):
    folder = ROOT / 'releases' / name
    manifest = json.loads((folder / 'manifest.json').read_text())
    actual = {str(p.relative_to(folder)): digest(p) for p in sorted(folder.rglob('*.py'))}
    if actual != manifest['files'] or digest(ROOT / 'config/layouts.json') != manifest['layout_sha256']:
        raise ValueError('Frozen program or placements changed')
    if digest(ROOT / 'cap/bridge.py') != manifest['controller_sha256']:
        raise ValueError('Controller changed after freeze; revalidate and freeze both versions again')
    return folder, manifest


def episode(release, layout, tag):
    folder, manifest = verify_release(release)
    run = ROOT / 'results' / tag / release / layout
    run.mkdir(parents=True, exist_ok=False)
    log = (run / 'simulator.log').open('w')
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONPATH=str(ROOT))
    start = time.monotonic()
    server = subprocess.Popen(['/isaac-sim/python.sh', '-u', '-m', 'cap.bridge', '--headless',
        '--run', str(run), '--layout', layout], cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    try:
        deadline = start + 180
        while not (run / 'ready.json').exists():
            if server.poll() is not None:
                raise RuntimeError(f'Simulator exited {server.returncode}; inspect {run}/simulator.log')
            if time.monotonic() > deadline:
                raise TimeoutError('Simulator startup timeout')
            time.sleep(.1)
        api = RobotAPI(run)
        api.call('start_evaluation')
        policy_start = time.monotonic()
        # The generated policy process receives neither layout nor evaluator data.
        penv = dict(os.environ, CAP_EXCHANGE=str(run), PYTHONPATH=str(folder), PYTHONDONTWRITEBYTECODE='1')
        with (run / 'policy.log').open('w') as policy_log:
            policy = subprocess.run(['/isaac-sim/python.sh', str(folder / 'policy.py')],
                cwd=folder, env=penv, stdout=policy_log, stderr=subprocess.STDOUT, timeout=240)
        result_file = run / 'private/evaluation.json'
        if not result_file.exists():
            api.finish()
        result = json.loads(result_file.read_text())
        if policy.returncode:
            result.update(success=False, reason='policy_execution_error')
        result.update(release=release, layout=layout, retries=0,
            wall_seconds=time.monotonic()-start, policy_returncode=policy.returncode,
            policy_wall_seconds=time.monotonic()-policy_start,
            manifest_sha256=digest(folder / 'manifest.json'))
        write_json(run / 'result.json', result)
        return result
    except Exception as exc:
        write_json(run / 'infrastructure_error.json', {'error': str(exc), 'wall_seconds': time.monotonic()-start})
        raise
    finally:
        try:
            if server.poll() is None:
                if not (run / 'private/evaluation.json').exists():
                    try:
                        RobotAPI(run, timeout=3).finish()
                    except Exception:
                        pass
                server.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid, signal.SIGTERM)
            try:
                server.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                server.wait()
        log.close()


def compare(first, second, tag):
    _, a = verify_release(first)
    _, b = verify_release(second)
    if a['model'] != b['model'] or a['controller_sha256'] != b['controller_sha256']:
        raise ValueError('Pair must use the same frozen model and controller')
    layouts = json.loads((ROOT / 'config/layouts.json').read_text())['placements']
    test = [p['id'] for p in layouts if p['split'] == 'test']
    assert len(test) == 10
    results = []
    for i, layout in enumerate(test):
        # Alternate order to avoid a single consistent order effect.
        for release in ([first, second] if i % 2 == 0 else [second, first]):
            existing = ROOT / 'results' / tag / release / layout / 'result.json'
            if existing.exists():
                result = json.loads(existing.read_text())
                _, frozen = verify_release(release)
                if result['manifest_sha256'] != digest(ROOT / 'releases' / release / 'manifest.json'):
                    raise ValueError('Stored episode belongs to another frozen program')
            else:
                result = episode(release, layout, tag)
            results.append(result)
            write_json(ROOT / 'results' / tag / 'paired_results.json', results)
            print(json.dumps({k: result[k] for k in ['release', 'layout', 'success', 'reason']}), flush=True)
    summary = {version: {'successes': sum(r['success'] for r in results if r['release'] == version),
        'episodes': 10, 'retries': 0, 'wall_seconds': sum(r['wall_seconds'] for r in results if r['release'] == version),
        'policy_wall_seconds': sum(r['policy_wall_seconds'] for r in results if r['release'] == version),
        'simulation_seconds': sum(r['elapsed_sim_s'] for r in results if r['release'] == version)}
        for version in [first, second]}
    write_json(ROOT / 'results' / tag / 'summary.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('lock')
    p.add_argument('name')
    p.add_argument('policy', type=Path)
    p.add_argument('--model', required=True)
    p = sub.add_parser('dev')
    p.add_argument('release')
    p.add_argument('--layout', choices=['dev_00', 'dev_01', 'dev_02'], default='dev_00')
    p.add_argument('--tag', required=True)
    p = sub.add_parser('compare')
    p.add_argument('first')
    p.add_argument('second')
    p.add_argument('--tag', required=True)
    sub.add_parser('audit')
    args = parser.parse_args()
    if args.command == 'lock':
        print(lock(args.name, args.policy, args.model))
    elif args.command == 'dev':
        print(json.dumps(episode(args.release, args.layout, args.tag), indent=2))
    elif args.command == 'compare':
        print(json.dumps(compare(args.first, args.second, args.tag), indent=2))
    else:
        before = json.loads((ROOT / 'results/pipette_before.json').read_text())
        after = inventory()
        changes = [p for p in before.keys() | after.keys() if before.get(p) != after.get(p)]
        result = {'checked_files': len(after), 'changed_files': changes}
        write_json(ROOT / 'results/pipette_audit.json', result)
        print(json.dumps(result, indent=2))
        if changes:
            raise SystemExit(1)


if __name__ == '__main__':
    main()
