"""Fresh development episodes; first verified success ends each task timer."""
import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from ablation.io import write_json,sha256,archive_depths
from cap.equipment import ROOT,add_pipette
from cap.client import RobotAPI
from recovery.run import verify_base

STUDY=ROOT/'results/redevelopment_20261113'
LEDGER=STUDY/'development_ledger.json'
LAYOUTS=STUDY/'layouts.json'
TASKS=['place_the_pipette_on_the_pipette_stand','place_the_petri_dish','open_the_water_bath_lid']
QUALIFICATION=ROOT/'results/portable_motion_20261112/pick_up_the_tube/franka_panda/dev_00/continuous_qualify_v1/qualification.json'


def stamp(epoch):
    return datetime.fromtimestamp(epoch,timezone.utc).isoformat()


def prepare():
    if LAYOUTS.exists():return
    add_pipette()
    from Data.task_registry import get_task_preset
    rows=[]
    for task in TASKS:
        preset=get_task_preset(task)
        rows.append({'task':task,'id':'dev_00','split':'dev',
          'group_offsets':{g.name:[0.,0.,0.] for g in preset.domain_randomization.translation_groups}})
    write_json(LAYOUTS,{'scope':'Fresh canonical development scenes; no past pipette-stand layout or object measurements reused.',
                       'placements':rows})


def run(args):
    inspection=bool(getattr(args,'inspection',False))
    ledger=json.loads(LEDGER.read_text())
    if args.task not in TASKS or ledger['tasks'][args.task]['first_success']:
        raise ValueError('Only unresolved authorized tasks may run')
    if ledger['tasks'][args.task]['started_epoch'] is None:
        epoch=time.time();ledger['tasks'][args.task].update(status='in_progress',started_epoch=epoch,
            started_utc=stamp(epoch),start_source='task development begins before episode preparation')
        write_json(LEDGER,ledger)
    prepare();add_pipette()
    from Data.task_registry import get_task_preset,get_task_timeout_seconds
    preset=get_task_preset(args.task)
    if preset.robot_id!='franka_panda':raise ValueError('This batch uses the original Franka task presets')
    folder=STUDY/args.task/'dev_00'/args.attempt;folder.mkdir(parents=True,exist_ok=False)
    base=verify_base()
    files=sorted(set(list(base)+[str(p.relative_to(ROOT)) for directory in ['cross_robot','redevelopment'] for p in (ROOT/directory).glob('*.py')]+['config/cross_robot_tools/franka_panda.json']))
    hashes={rel:sha256(ROOT/rel) for rel in files}
    for rel in files:
        dest=folder/'source_snapshot'/rel;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/rel,dest)
    epoch=time.time();original=get_task_timeout_seconds(preset)
    write_json(folder/'source_manifest.json',{'task':args.task,'robot':preset.robot_id,'split':'dev',
        'episode_kind':'inspection' if inspection else 'task','motion_policy':'continuous','files':hashes,'frozen_v2':base,
        'budget_sim_s':original,'original_timeout_sim_s':original,'started_epoch':epoch,
        'layouts_sha256':sha256(LAYOUTS),'qualification':str(QUALIFICATION),
        'new_batch_prior_task_data_excluded':args.task==TASKS[0]})
    ledger=json.loads(LEDGER.read_text())
    ledger['tasks'][args.task]['episodes'].append({'run':str(folder.relative_to(ROOT)),
        'launch_epoch':epoch,'status':'launching','counted_task_round':False})
    write_json(LEDGER,ledger)
    env=dict(os.environ,PYTHONPATH=str(ROOT),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    cmd=['/isaac-sim/python.sh','-u','-m','redevelopment.bridge','--headless','--run',str(folder),
         '--task',args.task,'--robot',preset.robot_id,'--layout','dev_00','--layouts',str(LAYOUTS),
         '--budget',str(original),'--tool',str(ROOT/'config/cross_robot_tools/franka_panda.json'),
         '--solver','limit_aware','--motion-policy','continuous','--qualification',str(QUALIFICATION)]
    if inspection:cmd.append('--inspection')
    if getattr(args,'contacts',False):cmd.append('--contacts')
    with (folder/'simulator.log').open('w') as log:
        process=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        write_json(folder/'process.json',{'pid':process.pid,'started_wall_epoch':time.time()})
        try:
            while not (folder/'ready.json').exists():
                if process.poll() is not None:raise RuntimeError('Startup failed; inspect simulator.log')
                if time.time()-epoch>240:raise TimeoutError('Startup exceeded240s')
                time.sleep(.2)
            ledger=json.loads(LEDGER.read_text());task=ledger['tasks'][args.task]
            if inspection:
                task['episodes'][-1].update(status='inspection_running',counted_task_round=False)
            else:
                RobotAPI(folder).call('start_evaluation')
                task['development_rounds']+=1;task['new_development_rounds']=task.get('new_development_rounds',0)+1
                task['episodes'][-1].update(status='running',counted_task_round=True,
                    task_round=task['development_rounds'],evaluation_started_epoch=time.time())
            write_json(LEDGER,ledger)
            print(json.dumps({'ready':str(folder),'task_round':None if inspection else task['development_rounds'],
                'inspection_only':inspection}),flush=True)
            while not (folder/'private/evaluation.json').exists():
                if process.poll() is not None:raise RuntimeError('Simulator terminated before finish')
                time.sleep(.2)
            native=json.loads((folder/'private/evaluation.json').read_text())
            proof=json.loads((folder/'visual_completion.json').read_text()) if (folder/'visual_completion.json').exists() else {}
            required='lid_removed_and_held' if args.task==TASKS[2] else 'released_and_stable'
            passed=bool(not inspection and native['success'] and not native.get('action_error') and proof.get('verdict')==required and native['elapsed_sim_s']<=original+1e-6)
            end=time.time();result={**native,'native_success':native['success'],'success':passed,
                'visual_verdict':proof.get('verdict','missing'),'task':args.task,'development':True,
                'original_timeout_sim_s':original,'development_budget_sim_s':original,
                'original_deadline_met':native['elapsed_sim_s']<=original,'finished_epoch':end,
                'finished_utc':stamp(end)}
            result['inspection_only']=inspection
            if not passed and native['success']:result['reason']='final_visual_completion_not_verified'
            write_json(folder/'result.json',result)
            ledger=json.loads(LEDGER.read_text());task=ledger['tasks'][args.task]
            task['episodes'][-1].update(status='inspection_completed' if inspection else 'completed',success=passed,finished_epoch=end,
                elapsed_sim_s=native['elapsed_sim_s'],reason=result['reason'])
            if passed and task['first_success'] is None:
                active_seconds=end-task['started_epoch']
                task.update(status='first_success',first_success={'run':str(folder.relative_to(ROOT)),
                    'epoch':end,'utc':stamp(end),'development_round':task['development_rounds']},
                    new_development_time_to_first_success_s=active_seconds,
                    development_time_to_first_success_s=task.get('historical_development_seconds',0.)+active_seconds,
                    raw_calendar_time_to_first_success_s=end-task.get('historical_started_epoch',task['started_epoch']),
                    between_development_sessions_s=task['started_epoch']-task.get('historical_development_end_epoch',task['started_epoch']))
            write_json(LEDGER,ledger);print(json.dumps(result,ensure_ascii=False),flush=True)
        except Exception as exc:
            write_json(folder/'infrastructure_error.json',{'error':str(exc),'epoch':time.time()})
            ledger=json.loads(LEDGER.read_text());ledger['tasks'][args.task]['episodes'][-1].update(status='infrastructure_error',error=str(exc))
            write_json(LEDGER,ledger);raise
        finally:
            if process.poll() is None:
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM)
                    try:process.wait(timeout=8)
                    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            archive_depths(folder)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--task',choices=TASKS,required=True);p.add_argument('--attempt',required=True)
    p.add_argument('--contacts',action='store_true',help='Install lid contact reporting before physics initialization')
    p.add_argument('--inspection',action='store_true',help='Read-only scene/robot inspection; never start evaluation or count a task round')
    run(p.parse_args())
