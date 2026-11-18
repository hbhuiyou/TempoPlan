"""Four-task pilot using the frozen v2 executor and versioned recovery overlay."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import numpy as np
from ablation.io import write_json,sha256,archive_depths
from ablation.run import inside,preflight
from cap.client import RobotAPI
from cap.equipment import ROOT,add_pipette,inventory

TASKS=['pick_up_the_tube','pick_up_the_pipette','place_the_centrifuge_tube_on_the_balance','take_out_the_petri_dish']
CONFIG=ROOT/'config/recovery_round1_layouts.json'
BASE='modular_skills_v2'
BASE_FILES=['modular/__init__.py','modular/bridge.py','modular/skills.py','modular/control.py',
    'modular/perception.py','modular/trajectory.py','modular/impedance.py','modular/metrics.py',
    'ablation/bridge.py','ablation/io.py','cap/client.py','cap/geometry.py','cap/equipment.py']
OVERLAY_FILES=['recovery/__init__.py','recovery/bridge.py','recovery/control.py','recovery/run.py',
               'modular/programs.py','modular/run.py','ablation/run.py']
TIMEOUTS=dict(zip(TASKS,[7,12,10,10]))


def verify_base():
    frozen=json.loads((ROOT/'releases'/BASE/'manifest.json').read_text())
    assert all(sha256(ROOT/p)==frozen['files'][p] for p in BASE_FILES),'v2 executor was modified'
    assert all(sha256(ROOT/'releases'/BASE/p)==digest for p,digest in frozen['files'].items())
    return {p:frozen['files'][p] for p in BASE_FILES}


def prepare():
    if CONFIG.exists():raise FileExistsError('Pilot layouts already exist')
    add_pipette()
    from Data.DomainRandomization.sampling import sample_group_offsets
    from Data.DomainRandomization.task_configs import TASK_DOMAIN_RANDOMIZATION_CONFIGS
    old=json.loads((ROOT/'config/modular_five_task_layouts.json').read_text())['placements']
    rng=np.random.default_rng(2026110901);rows=[]
    for task in TASKS:
        previous=[np.array(next(iter(r['group_offsets'].values()))) for r in old if r['task']==task]
        for label,condition in [('pilot_00','natural')]+([('probe_00','controlled_empty_grasp')] if task==TASKS[0] else []):
            for _ in range(10000):
                offsets=sample_group_offsets(TASK_DOMAIN_RANDOMIZATION_CONFIGS[task],rng)
                point=np.array(next(iter(offsets.values())))
                if min(np.linalg.norm(point-p) for p in previous)>=.03:break
            else:raise RuntimeError('Could not sample independent pilot placement')
            previous.append(point);rows.append(dict(task=task,id=label,split='pilot',condition=condition,group_offsets=offsets))
    write_json(CONFIG,{'seed':2026110901,'minimum_separation_from_previous_per_task_m':.03,'placements':rows})
    OUT=ROOT/'results/recovery_round1';OUT.mkdir(exist_ok=True)
    write_json(OUT/'pipette_before.json',inventory())
    print(json.dumps({'natural_episodes':4,'controlled_probe':1,'base_release':BASE}))


def run(task,layout,tag='recovery_round1'):
    if task not in TASKS:raise ValueError('Task is not in the active four-task study')
    add_pipette()
    from Data.task_registry import get_task_preset, get_task_timeout_seconds
    original = get_task_timeout_seconds(get_task_preset(task))
    base=verify_base();row=next(r for r in json.loads(CONFIG.read_text())['placements'] if r['task']==task and r['id']==layout)
    folder=inside(ROOT/'results'/tag/task/layout);folder.mkdir(parents=True,exist_ok=False)
    overlay={p:sha256(ROOT/p) for p in OVERLAY_FILES}
    for p in OVERLAY_FILES:
        target=folder/'source_snapshot'/p;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/p,target)
    write_json(folder/'source_manifest.json',{'task':task,'layout':layout,'split':'pilot','condition':row['condition'],
        'base_release':BASE,'base_files':base,'overlay_files':overlay,'layouts_sha256':sha256(CONFIG),
        'original_timeout_sim_s':original,'recovery_budget_sim_s':original,'max_attempts':2,
        'development_pilot_not_frozen_generalization_test':True,'physics_pauses_for_model':True})
    env=dict(os.environ,PYTHONPATH=str(ROOT),PYTHONDONTWRITEBYTECODE='1')
    preflight(folder/'environment.json');started=time.monotonic()
    with (folder/'simulator.log').open('w') as log:
        server=subprocess.Popen(['/isaac-sim/python.sh','-u','-m','recovery.bridge','--headless','--run',str(folder),
            '--task',task,'--layout',layout,'--layouts',str(CONFIG),'--budget',str(original)],cwd=ROOT,env=env,
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            while not (folder/'ready.json').exists():
                if server.poll() is not None:raise RuntimeError('Simulator startup failed')
                if time.monotonic()-started>180:raise TimeoutError('Startup timeout')
                time.sleep(.1)
            RobotAPI(folder).call('start_evaluation');write_json(folder/'interactive_ready.json',{'server_pid':server.pid})
            print(json.dumps({'interactive_ready':str(folder)}),flush=True)
            while not ((folder/'private/evaluation.json').exists() and (folder/'private/original_deadline.json').exists()):
                if server.poll() is not None:raise RuntimeError('Simulator exited before evaluation')
                time.sleep(.1)
            result=json.loads((folder/'private/evaluation.json').read_text())
            deadline=json.loads((folder/'private/original_deadline.json').read_text())
            error=(folder/'controller_error.json').exists()
            result.update(base_release=BASE,layout=layout,condition=row['condition'],wall_seconds=time.monotonic()-started,
                original_timeout_sim_s=original,recovery_budget_sim_s=original,
                original_deadline_success=bool(deadline['success'] and not deadline['action_error']),
                protocol='recovery_round1')
            if error:result.update(success=False,reason='controller_execution_error')
            if result['elapsed_sim_s'] > original+1e-6:
                result.update(success=False,reason='original_deadline_exceeded')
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


def main():
    p=argparse.ArgumentParser();s=p.add_subparsers(dest='command',required=True);s.add_parser('prepare')
    r=s.add_parser('run');r.add_argument('--task',required=True,choices=TASKS);r.add_argument('--layout',required=True)
    r.add_argument('--tag',default='recovery_round1');a=p.parse_args()
    if a.command=='prepare':prepare()
    else:run(a.task,a.layout,a.tag)


if __name__=='__main__':main()
