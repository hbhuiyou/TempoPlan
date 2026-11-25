"""Task-agnostic episode runner and separated development/test layouts."""
import argparse
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import time
import numpy as np
from ablation.io import write_json,sha256,archive_depths
from ablation.run import inside,preflight
from cap.equipment import ROOT,add_pipette,inventory
from cap.client import RobotAPI

CONFIG=ROOT/'config/modular_five_task_layouts.json'
TASKS=['pick_up_the_tube','pick_up_the_pipette','close_the_centrifuge_lid',
       'place_the_centrifuge_tube_on_the_balance','take_out_the_petri_dish']
CORE=['modular/__init__.py','modular/bridge.py','modular/metrics.py','modular/impedance.py','modular/trajectory.py','modular/programs.py','modular/skills.py','modular/perception.py','modular/control.py',
      'modular/run.py','ablation/bridge.py','ablation/io.py','cap/client.py','cap/geometry.py','cap/equipment.py']


def prepare():
    if CONFIG.exists():raise FileExistsError('Layouts are already defined')
    add_pipette()
    from Data.DomainRandomization.sampling import sample_group_offsets
    from Data.DomainRandomization.task_configs import TASK_DOMAIN_RANDOMIZATION_CONFIGS
    rng=np.random.default_rng(2026110603);placements=[]
    for task in TASKS:
        if task=='close_the_centrifuge_lid':rng=np.random.default_rng(2026110604)
        if task=='place_the_centrifuge_tube_on_the_balance':rng=np.random.default_rng(2026110605)
        previous=[]
        for split,count in [('dev',1),('test',3)]:
            for i in range(count):
                for _ in range(10000):
                    offsets=sample_group_offsets(TASK_DOMAIN_RANDOMIZATION_CONFIGS[task],rng)
                    xyz=np.array(next(iter(offsets.values())))
                    if not previous or min(np.linalg.norm(xyz-p) for p in previous)>=.025:break
                else:raise RuntimeError('Cannot sample separated placements')
                previous.append(xyz)
                placements.append({'task':task,'id':f'{split}_{i:02}','split':split,'group_offsets':offsets})
    write_json(CONFIG,{'seed_original_tasks':2026110603,'seed_close_task':2026110604,
        'seed_additional_tasks':2026110605,'within_task_minimum_separation_m':.025,'placements':placements})
    before=ROOT/'results/modular_pipette_before.json'
    if not before.exists():write_json(before,inventory())
    print(json.dumps({'tasks':TASKS,'dev_per_task':1,'test_per_task':3}))


def freeze(name):
    folder=inside(ROOT/'releases'/name);folder.mkdir(exist_ok=False)
    files={p:sha256(ROOT/p) for p in CORE}
    for name in CORE:
        target=folder/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,target)
    write_json(folder/'manifest.json',{'files':files,'layouts_sha256':sha256(CONFIG),
        'scope':'reusable low-level modules; planner adapts task compositions using image observations',
        'training':False,'model':'current Codex session, exact deployment ID unavailable'})
    print(json.dumps({'release':str(folder),'manifest_sha256':sha256(folder/'manifest.json')}))


def run(task,layout,tag,release=None):
    row=next(p for p in json.loads(CONFIG.read_text())['placements'] if p['task']==task and p['id']==layout)
    if row['split']=='test' and not release:raise ValueError('Freeze shared modules before test positions')
    files={p:sha256(ROOT/p) for p in CORE}
    if release:
        manifest=json.loads((inside(ROOT/'releases'/release)/'manifest.json').read_text())
        assert files==manifest['files'] and sha256(CONFIG)==manifest['layouts_sha256'],'Frozen modules changed'
    folder=inside(ROOT/'results'/tag/task/layout);folder.mkdir(parents=True,exist_ok=False)
    write_json(folder/'source_manifest.json',{'files':files,'task':task,'layout':layout,'split':row['split'],
        'release':release,'layouts_sha256':sha256(CONFIG),'physics_pauses_for_model':True})
    env=dict(os.environ,PYTHONPATH=str(ROOT),PYTHONDONTWRITEBYTECODE='1')
    preflight(folder/'environment.json');start=time.monotonic()
    with (folder/'simulator.log').open('w') as log:
        server=subprocess.Popen(['/isaac-sim/python.sh','-u','-m','modular.bridge','--headless','--run',str(folder),
            '--task',task,'--layout',layout,'--layouts',str(CONFIG)],cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            while not (folder/'ready.json').exists():
                if server.poll() is not None:raise RuntimeError('Simulator startup failed')
                if time.monotonic()-start>180:raise TimeoutError('Simulator startup timeout')
                time.sleep(.1)
            RobotAPI(folder).call('start_evaluation')
            write_json(folder/'interactive_ready.json',{'server_pid':server.pid})
            print(json.dumps({'interactive_ready':str(folder)}),flush=True)
            active=time.monotonic()
            while not (folder/'private/evaluation.json').exists():
                if server.poll() is not None:raise RuntimeError('Simulator exited before evaluation')
                time.sleep(.1)
            result=json.loads((folder/'private/evaluation.json').read_text())
            if (folder/'controller_error.json').exists():result.update(success=False,reason='controller_execution_error')
            result.update(layout=layout,split=row['split'],release=release,wall_seconds=time.monotonic()-start,
                interaction_wall_seconds=time.monotonic()-active)
            write_json(folder/'result.json',result)
            print(json.dumps({k:v for k,v in result.items() if k!='metrics'}),flush=True)
        except Exception as exc:
            write_json(folder/'infrastructure_error.json',{'error':str(exc)});raise
        finally:
            if server.poll() is None:
                try:server.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid,signal.SIGTERM)
                    try:server.wait(timeout=8)
                    except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
            archive_depths(folder)


if __name__=='__main__':
    p=argparse.ArgumentParser();s=p.add_subparsers(dest='command',required=True)
    s.add_parser('prepare');f=s.add_parser('freeze');f.add_argument('name')
    r=s.add_parser('run');r.add_argument('--task',required=True);r.add_argument('--layout',required=True)
    r.add_argument('--tag',required=True);r.add_argument('--release')
    a=p.parse_args()
    if a.command=='prepare':prepare()
    elif a.command=='freeze':freeze(a.name)
    else:run(a.task,a.layout,a.tag,a.release)
