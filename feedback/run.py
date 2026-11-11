"""Fresh simulator per paired episode; freeze before any new test images."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import shutil
import numpy as np
from ablation.io import write_json, sha256, archive_depths
from ablation.run import preflight, inside
from cap.equipment import ROOT, inventory
from cap.client import RobotAPI
from feedback.bridge import MODES

LAYOUTS = ROOT/'config/feedback_layouts_20261106.json'
STUDY = ROOT/'results/feedback_paired_6'
SOURCES = ['feedback/__init__.py','feedback/bridge.py','feedback/control.py','feedback/run.py',
           'feedback/STUDY.md','staged/bridge.py','ablation/bridge.py','ablation/perception.py',
           'ablation/io.py','ablation/run.py','cap/client.py','cap/equipment.py','cap/geometry.py']


def prepare():
    if LAYOUTS.exists() or (STUDY/'manifest.json').exists():
        raise FileExistsError('Do not replace frozen study')
    old = []
    for name in ['layouts.json', 'multiview_layouts_20261106.json']:
        old.extend(p['group_offsets']['tube_and_rack'] for p in json.loads((ROOT/'config'/name).read_text())['placements'])
    rng = np.random.default_rng(2026110602)
    placements = []
    for i in range(6):
        for _ in range(10000):
            xyz = np.array([rng.uniform(-.30, -.05), rng.uniform(-.15, .15), 0])
            if min(np.linalg.norm(xyz-np.array(p)) for p in old) >= .015:
                break
        else:
            raise RuntimeError('Cannot sample separated layouts')
        old.append(xyz.tolist())
        placements.append({'id':f'new_{i:02}', 'split':'test', 'group_offsets':{'tube_and_rack':xyz.tolist()}})
    write_json(LAYOUTS, {'seed':2026110602, 'minimum_separation_m':.015, 'placements':placements})
    orders = [('fixed','all','adaptive'), ('all','adaptive','fixed'), ('adaptive','fixed','all'),
              ('fixed','adaptive','all'), ('adaptive','all','fixed'), ('all','fixed','adaptive')]
    schedule = [{'layout':p['id'], 'mode':m} for p,order in zip(placements,orders) for m in order]
    STUDY.mkdir(parents=True,exist_ok=True)
    files = {p:sha256(ROOT/p) for p in SOURCES}
    write_json(STUDY/'manifest.json', {'files':files, 'layouts_sha256':sha256(LAYOUTS), 'schedule':schedule,
               'model':'current Codex session; exact deployment ID unavailable; no weight updates',
               'sample_size':6, 'conditions':list(MODES), 'independent_reset_per_episode':True,
               'no_tuning_after_test_start':True, 'external_unattended_api':False})
    for name in SOURCES:
        target = STUDY/'source_snapshot'/name
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(ROOT/name,target)
    write_json(STUDY/'pipette_before.json', inventory())
    print(json.dumps({'schedule':schedule}))


def verify():
    manifest = json.loads((STUDY/'manifest.json').read_text())
    assert all(sha256(ROOT/p)==h for p,h in manifest['files'].items()), 'Frozen source changed'
    assert sha256(LAYOUTS)==manifest['layouts_sha256']
    return manifest


def run(layout, mode):
    manifest = verify()
    assert {'layout':layout,'mode':mode} in manifest['schedule']
    folder = inside(STUDY/mode/layout)
    folder.mkdir(parents=True,exist_ok=False)
    write_json(folder/'condition.json', {'layout':layout, 'mode':mode, 'manifest_sha256':sha256(STUDY/'manifest.json')})
    preflight(folder/'environment.json')
    env = dict(os.environ,PYTHONPATH=str(ROOT),PYTHONDONTWRITEBYTECODE='1')
    started = time.monotonic()
    with (folder/'simulator.log').open('w') as log:
        server = subprocess.Popen(['/isaac-sim/python.sh','-u','-m','feedback.bridge','--headless',
            '--run',str(folder),'--layout',layout,'--layouts',str(LAYOUTS),'--mode',mode],
            cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            while not (folder/'ready.json').exists():
                if server.poll() is not None:
                    raise RuntimeError('Simulator startup failed; inspect log')
                if time.monotonic()-started>180:
                    raise TimeoutError('Simulator startup timed out')
                time.sleep(.1)
            RobotAPI(folder).call('start_evaluation')
            write_json(folder/'interactive_ready.json',{'server_pid':server.pid})
            print(json.dumps({'interactive_ready':str(folder)}),flush=True)
            active = time.monotonic()
            while not (folder/'private/evaluation.json').exists():
                if server.poll() is not None:
                    raise RuntimeError('Server exited before evaluation')
                time.sleep(.1)
            result = json.loads((folder/'private/evaluation.json').read_text())
            result.update(layout=layout,mode=mode,task_retries=0,wall_seconds=time.monotonic()-started,
                          interaction_wall_seconds=time.monotonic()-active,
                          manifest_sha256=sha256(STUDY/'manifest.json'))
            write_json(folder/'result.json',result)
            print(json.dumps({k:v for k,v in result.items() if k!='metrics'}),flush=True)
        except Exception as exc:
            write_json(folder/'infrastructure_error.json',{'error':str(exc)})
            raise
        finally:
            if server.poll() is None:
                try:
                    server.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid,signal.SIGTERM)
                    try: server.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid,signal.SIGKILL)
                        server.wait()
            archive_depths(folder)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--prepare',action='store_true')
    parser.add_argument('--layout')
    parser.add_argument('--mode',choices=MODES)
    args=parser.parse_args()
    if args.prepare: prepare()
    else: run(args.layout,args.mode)
