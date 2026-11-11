"""Execute explicit image-reviewed model decisions; never invent model output.

The current Codex session supplies a decision only after viewing its referenced
images. This is an interactive harness, not an autonomous external VLM service.
Wrist-stage commands use RGB review and robot-relative motion only.
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np
from ablation.io import write_json, sha256
from ablation.run import inside
from ablation.perception import locate
from cap.client import RobotAPI
from cap.geometry import vector3


def paths(run):
    run=inside(run)
    return run, run/'model_state.json'


def observe(run, views, geometry=False):
    run, state_file=paths(run)
    api=RobotAPI(run)
    observation=api.call('observe', views=views, geometry=geometry)
    state=json.loads(state_file.read_text()) if state_file.exists() else {'coarse_done':False, 'decisions':0}
    state.update(measurement_id=observation['measurement_id'], phase=observation['phase'], views=views,
                 observed_images={k:v['rgb'] for k,v in observation['cameras'].items()},
                 robot=observation['robot'])
    if geometry:
        measurement=locate({**observation, 'cameras': {'top':observation['cameras']['top']}}, 'top')
        rim=np.array(measurement['rim_point_world_m'])
        grasp=rim-.1034*np.array([math.sin(.5),0,-math.cos(.5)])+[0,0,-.025]
        state['coarse_approach_world_m']=(grasp+[0,0,.05]).tolist()
        write_json(run/'coarse_measurement.json',measurement)
    write_json(state_file,state)
    # The model sees RGB and own-robot feedback; fixed-camera geometry is
    # used only by the coarse helper, never supplied for wrist alignment.
    packet={k:state[k] for k in ['measurement_id','phase','observed_images','robot','coarse_done']}
    if geometry:
        packet['fixed_camera_coarse_approach_world_m']=state['coarse_approach_world_m']
    write_json(run/'observations'/observation['measurement_id']/'model_packet.json',packet)
    return packet


def validate_decision(state, decision):
    if not state['measurement_id'] or decision.get('measurement_id') != state['measurement_id']:
        raise ValueError('Decision must reference the latest observation')
    if not str(decision.get('visual_reason','')).strip():
        raise ValueError('Record the model conclusion from the inspected images')
    inspected=decision.get('inspected_views',[])
    if not inspected or len(set(inspected)) != len(inspected) or not set(inspected)<=set(state['views']):
        raise ValueError('Inspected views must be a nonempty subset of supplied images')
    kind=decision['action']
    if kind=='coarse_approach' and (state['phase']!='fixed' or state['coarse_done']):
        raise ValueError('Coarse approach is permitted once before wrist handoff')
    if kind=='enable_wrist' and (state['phase']!='fixed' or not state['coarse_done']):
        raise ValueError('Review the fixed-camera coarse approach before wrist handoff')
    if kind in ['move','close','lift'] and not state['coarse_done']:
        raise ValueError('Grasp actions require the completed coarse approach')
    if kind in ['move','close'] and state['phase']=='fine' and 'wrist' not in inspected:
        raise ValueError('Fine correction/closure requires a reviewed wrist image')
    if kind=='move':
        delta=vector3(decision['xyz_m'],.02)
        if np.linalg.norm(delta[:2])>.006+1e-9:
            raise ValueError('Lateral fine correction is limited to 6 mm per review')
    if kind=='close' and state.get('gripper_closed',False):
        raise ValueError('One closure per episode; do not hide a retry')
    if kind not in ['coarse_approach','enable_wrist','move','close','lift','hold','finish']:
        raise ValueError('Unknown decision action')


def decide(run, decision):
    run,state_file=paths(run)
    state=json.loads(state_file.read_text())
    validate_decision(state,decision)
    api=RobotAPI(run)
    mid=state['measurement_id']
    record={**decision,'origin':'current Codex session after tool image inspection; exact deployment ID unavailable',
            'image_evidence':{k:{'path':state['observed_images'][k], 'sha256':sha256(state['observed_images'][k])}
                              for k in decision['inspected_views']}}
    index=state['decisions']
    file=run/'model_decisions'/f'decision_{index:04}.json'
    write_json(file,record)
    state['decisions']+=1
    state['measurement_id']=None
    write_json(state_file,state)
    try:
        action=decision['action']
        if action=='coarse_approach':
            target=np.asarray(state['coarse_approach_world_m'])
            if min(state['robot']['finger_position_m'])<.035:
                api.open_gripper(mid)
            api.rotate_tool([0,-.25,0],mid)
            api.rotate_tool([0,-.25,0],mid)
            # No wrist observation is taken during this helper.
            def robot_observe():
                return api.call('observe',views=['top'],geometry=False)
            def translate(target):
                for _ in range(20):
                    o=robot_observe()
                    d=np.asarray(target)-o['robot']['hand_position_world_m']
                    distance=np.linalg.norm(d)
                    if distance<.008:
                        return
                    api.move_relative((d*min(1.,.095/distance)).tolist(),mid,.25)
                raise RuntimeError('Coarse approach did not converge')
            hand=robot_observe()['robot']['hand_position_world_m']
            translate([hand[0],hand[1],target[2]])
            translate(target)
            state['coarse_done']=True
            result={'status':'coarse_approach_complete; fixed-camera model review required'}
        elif action=='enable_wrist':
            result=api.call('enable_wrist',measurement_id=mid,visual_reason=decision['visual_reason'])
            state['phase']='fine'
        elif action=='move':
            result=api.move_relative(decision['xyz_m'],mid,.12)
        elif action=='close':
            result=api.close_gripper(mid)
            state['gripper_closed']=True
        elif action=='lift':
            result=api.move_relative([0,0,.05],mid,.25)
        elif action=='hold':
            result=api.hold(.5,mid)
        else:
            result=api.finish()
        record['execution_result']=result
    except Exception as exc:
        record['execution_error']=str(exc)
        write_json(file,record)
        raise
    # Every decision consumes its observation. A new review is required.
    state['measurement_id']=None
    write_json(state_file,state)
    write_json(file,record)
    return result


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',required=True)
    sub=parser.add_subparsers(dest='command',required=True)
    obs=sub.add_parser('observe')
    obs.add_argument('--views',nargs='+',default=['top','main'])
    obs.add_argument('--geometry',action='store_true')
    decision=sub.add_parser('decide')
    decision.add_argument('--file',required=True)
    args=parser.parse_args()
    if args.command=='observe':
        result=observe(args.run,args.views,args.geometry)
    else:
        result=decide(args.run,json.loads(Path(args.file).read_text()))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
