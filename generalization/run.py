"""New task trials with explicit development time and original-budget verification."""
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
from ablation.run import preflight,inside
from cap.client import RobotAPI
from cap.equipment import ROOT,add_pipette
from generalization.timing import STUDY,initialize,transition,register_episode
from recovery.run import BASE_FILES,verify_base

PLACEMENT_TASKS={'place_the_pipette_on_the_pipette_stand','place_the_petri_dish',
                 'place_the_centrifuge_tube_on_the_balance'}


def prepare(task):
    initialize();data=json.loads((STUDY/'timing.json').read_text())
    if task not in data['tasks'] or task in data['excluded']:raise ValueError('Task outside current authorized scope')
    path=STUDY/task/'layouts.json'
    if path.exists():return path
    add_pipette()
    from Data.task_registry import get_task_preset
    from Data.DomainRandomization.sampling import sample_group_offsets
    preset=get_task_preset(task)
    surface=any(g.surface_placement for g in preset.domain_randomization.translation_groups)
    rng=np.random.default_rng(20261110+list(data['tasks']).index(task))
    rows=[]
    for split,count in [('dev',1),('test',3)]:
        for i in range(count):
            row={'id':f'{split}_{i:02}','task':task,'split':split}
            if surface:row['scene_seed']=int(rng.integers(0,2**31-1))
            else:row['group_offsets']=sample_group_offsets(preset.domain_randomization,rng)
            rows.append(row)
    write_json(path,{'seed':20261110+list(data['tasks']).index(task),'placements':rows})
    return path


def run(task,layout,attempt):
    config=prepare(task);add_pipette()
    from Data.task_registry import get_task_preset,get_task_timeout_seconds
    preset=get_task_preset(task)
    if preset.robot_id not in {'franka_panda','nero_gripper_d435'}:raise ValueError('Hardware adapter required')
    row=next(r for r in json.loads(config.read_text())['placements'] if r['id']==layout)
    if task=='microscope_observation':raise ValueError('No original evaluator; observation-only validation requires a separate protocol')
    original=get_task_timeout_seconds(preset);budget=30. if row['split']=='dev' else original
    folder=inside(STUDY/task/layout/attempt);folder.mkdir(parents=True,exist_ok=False)
    files=BASE_FILES+['modular/programs.py','recovery/bridge.py','recovery/control.py','generalization/run.py','generalization/act.py',
                     'generalization/programs.py','generalization/timing.py','generalization/alignment.py','generalization/pipette_transfer.py','generalization/observe.py']
    if preset.robot_id=='nero_gripper_d435':files+=['generalization/nero_bridge.py','config/nero_tool.json']
    base=verify_base()
    snapshot={p:sha256(ROOT/p) for p in files}
    for p in files:
        target=folder/'source_snapshot'/p;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/p,target)
    write_json(folder/'source_manifest.json',{'task':task,'split':row['split'],'layout':layout,
        'base_files':base,'files':snapshot,'layouts_sha256':sha256(config),
        'original_timeout_sim_s':original,'recovery_budget_sim_s':budget,'max_attempts':2,
        'development_not_zero_shot':row['split']=='dev','physics_pauses_for_model':True,
        'protocol':'generalization_20261110','evaluator':'original Pipette evaluator, unchanged'})
    transition(task,'startup','Starting actual Isaac Sim process; includes startup and GPU checks')
    preflight(folder/'environment.json')
    env=dict(os.environ,PYTHONPATH=str(ROOT),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    started=time.monotonic()
    with (folder/'simulator.log').open('w') as log:
        bridge_module='generalization.nero_bridge' if preset.robot_id=='nero_gripper_d435' else 'recovery.bridge'
        server=subprocess.Popen(['/isaac-sim/python.sh','-u','-m',bridge_module,'--headless',
            '--run',str(folder),'--task',task,'--layout',layout,'--layouts',str(config),'--budget',str(budget)],
            cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        write_json(folder/'process.json',{'pid':server.pid,'started_wall_epoch':time.time()})
        try:
            while not (folder/'ready.json').exists():
                if server.poll() is not None:raise RuntimeError('Simulator startup failed; see simulator.log')
                if time.monotonic()-started>240:raise TimeoutError('Simulator startup exceeded 240 seconds')
                time.sleep(.2)
            RobotAPI(folder).call('start_evaluation')
            write_json(folder/'interactive_ready.json',{'pid':server.pid})
            transition(task,'execution_and_debugging','Model observes actual images and executes task')
            print(json.dumps({'interactive_ready':str(folder),'budget_sim_s':budget}),flush=True)
            while not (folder/'private/evaluation.json').exists():
                if server.poll() is not None:raise RuntimeError('Simulator exited before evaluation')
                time.sleep(.2)
            result=json.loads((folder/'private/evaluation.json').read_text())
            result['original_evaluator_success']=bool(result['success'])
            if (folder/'controller_error.json').exists():result.update(success=False,reason='controller_execution_error')
            if task in PLACEMENT_TASKS:
                visual=json.loads((folder/'visual_placement.json').read_text()) if (folder/'visual_placement.json').exists() else None
                result['visual_placement_verdict']=visual['verdict'] if visual else 'missing'
                if result['success'] and result['visual_placement_verdict']!='released_and_stable':
                    result.update(success=False,reason='placement_not_visually_verified_after_release')
            result.update(task=task,split=row['split'],layout=layout,attempt=attempt,
                original_budget_sim_s=original,actual_budget_sim_s=budget,
                episode_wall_s=time.monotonic()-started,protocol='generalization_20261110')
            write_json(folder/'result.json',result)
            transition(task,'verification_and_reporting','Audit completed episode and update per-task ledger')
            register_episode(task,folder)
            print(json.dumps({k:v for k,v in result.items() if k!='metrics'}),flush=True)
        except Exception as exc:
            write_json(folder/'infrastructure_error.json',{'error':str(exc),'wall_s':time.monotonic()-started})
            raise
        finally:
            if server.poll() is None:
                try:server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid,signal.SIGTERM)
                    try:server.wait(timeout=8)
                    except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
            archive_depths(folder)


def main():
    p=argparse.ArgumentParser();p.add_argument('--task',required=True);p.add_argument('--layout',default='dev_00')
    p.add_argument('--attempt',required=True);a=p.parse_args();run(a.task,a.layout,a.attempt)


if __name__=='__main__':main()
