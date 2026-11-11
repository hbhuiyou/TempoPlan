"""Start one live episode for the current model to inspect and control."""
import argparse
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import time
from ablation.io import write_json, archive_depths, sha256
from ablation.run import inside, preflight, LAYOUTS
from cap.equipment import ROOT
from cap.client import RobotAPI


def run(layout, tag):
    rows = json.loads(LAYOUTS.read_text())['placements']
    row = next(r for r in rows if r['id'] == layout)
    if row['split'] == 'test':
        raise ValueError('This interactive prototype uses development/regression positions only')
    folder = inside(ROOT/'results'/tag/layout)
    folder.mkdir(parents=True, exist_ok=False)
    preflight(folder/'environment.json')
    paths = ['staged/__init__.py', 'staged/bridge.py', 'staged/control.py', 'staged/run.py',
             'ablation/bridge.py', 'ablation/perception.py', 'ablation/io.py',
             'cap/client.py', 'cap/equipment.py', 'cap/geometry.py']
    write_json(folder/'source_manifest.json', {'files': {p: sha256(ROOT/p) for p in paths},
               'layouts_sha256': sha256(LAYOUTS), 'mode': 'live_current_model_image_review',
               'wrist_metadata_exposed': False, 'external_model_api_used': False,
               'simulation_paused_while_model_thinks': True,
               'success_criteria': 'original evaluator; 7 simulation seconds; execution errors fail'})
    for name in paths:
        target=folder/'source_snapshot'/name
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(ROOT/name,target)
    env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONDONTWRITEBYTECODE='1')
    start = time.monotonic()
    with (folder/'simulator.log').open('w') as output:
        server = subprocess.Popen(['/isaac-sim/python.sh', '-u', '-m', 'staged.bridge', '--headless',
            '--run', str(folder), '--layout', layout, '--layouts', str(LAYOUTS)],
            cwd=ROOT, env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while not (folder/'ready.json').exists():
                if server.poll() is not None:
                    raise RuntimeError('Simulator startup failed')
                if time.monotonic()-start > 180:
                    raise TimeoutError('Simulator startup timeout')
                time.sleep(.1)
            RobotAPI(folder).call('start_evaluation')
            write_json(folder/'interactive_ready.json', {'run': str(folder), 'server_pid': server.pid})
            print(json.dumps({'interactive_ready': str(folder)}), flush=True)
            while not (folder/'private/evaluation.json').exists():
                if server.poll() is not None:
                    raise RuntimeError('Simulator exited before finish')
                time.sleep(.2)
            result = json.loads((folder/'private/evaluation.json').read_text())
            result.update(mode='staged_live_model', layout=layout, task_retries=0,
                          wall_seconds=time.monotonic()-start)
            write_json(folder/'result.json', result)
            print(json.dumps({k:v for k,v in result.items() if k!='metrics'}), flush=True)
        finally:
            if server.poll() is None:
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGTERM)
                    try:
                        server.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait()
            archive_depths(folder)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--layout', default='dev_00')
    parser.add_argument('--tag', required=True)
    args=parser.parse_args()
    run(args.layout,args.tag)
