"""Image-reviewed compositions of the same built-in skills across tasks."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from platform_adapter.ablation.io import write_json, sha256
from platform_adapter.cap.equipment import inside
from platform_adapter.cap.client import RobotAPI
from platform_adapter.modular.skills import MotionSkills
from platform_adapter.modular.perception import point_from_pixel,point_from_region

METHODS={'move','move_continuous','move_to','push','force_push','rotate','approach','descend','gripper','grasp','lift','hold','place','press'}


def observe(run):
    run=inside(run);state_file=run/'planner_state.json'
    state=json.loads(state_file.read_text()) if state_file.exists() else {'decisions':0,'landmarks':{},'wrist_enabled':False}
    views=['top','main']+(['wrist'] if state['wrist_enabled'] else [])
    api=RobotAPI(run)
    observation=api.call('observe',views=views,geometry=not state['wrist_enabled'])
    state.update(observation=observation,measurement_id=observation['measurement_id'],views=views,
                 review_started_monotonic=time.monotonic())
    write_json(state_file,state)
    panel=Image.new('RGB',(640*len(views),668),'white');draw=ImageDraw.Draw(panel)
    for i,key in enumerate(views):
        panel.paste(Image.open(observation['cameras'][key]['rgb']),(640*i,28))
        draw.text((640*i+10,7),key,fill='black')
        # Local pixel coordinates for explicit model pointing. Raw images
        # remain untouched; these reference lines reveal no simulator truth.
        for coordinate in range(80,640,80):
            draw.line((640*i+coordinate,28,640*i+coordinate,667),fill=(85,85,85),width=1)
            draw.line((640*i,28+coordinate,640*(i+1)-1,28+coordinate),fill=(85,85,85),width=1)
            draw.text((640*i+coordinate+2,30),str(coordinate),fill=(255,210,0))
            draw.text((640*i+2,30+coordinate),str(coordinate),fill=(255,210,0))
    path=run/'observations'/state['measurement_id']/'review.png';panel.save(path)
    packet={'measurement_id':state['measurement_id'],'views':views,'robot':observation['robot'],
            'capabilities':api.call('capabilities'),'landmarks':state['landmarks'],'panel':str(path)}
    write_json(path.parent/'planner_packet.json',packet)
    return packet


def resolve(value,landmarks):
    if isinstance(value,dict) and 'anchor' in value:
        if set(value)-{'anchor','offset_m'}:raise ValueError('Unknown anchor fields')
        point=np.array(landmarks[value['anchor']]['point_world_m'])
        offset=np.asarray(value.get('offset_m',[0,0,0]),float)
        if offset.shape!=(3,) or not np.isfinite(offset).all() or np.linalg.norm(offset)>.5:
            raise ValueError('Invalid anchor offset')
        return (point+offset).tolist()
    if isinstance(value,dict):return {k:resolve(v,landmarks) for k,v in value.items()}
    if isinstance(value,list):return [resolve(v,landmarks) for v in value]
    return value


def validate(state,decision):
    if not state.get('measurement_id') or decision.get('measurement_id')!=state['measurement_id']:
        raise ValueError('Fresh visual measurement required')
    if decision.get('inspected_views')!=state['views'] or not str(decision.get('visual_reason','')).strip():
        raise ValueError('Review supplied images and record actual conclusion')
    steps=decision.get('steps',[])
    if not isinstance(steps,list) or not 1<=len(steps)<=12:raise ValueError('Use 1..12 skill steps')
    for step in steps:
        if step.get('skill') not in METHODS|{'ground','enable_wrist','finish'}:
            raise ValueError('Unknown skill')
    if any(s['skill']=='finish' for s in steps) and (len(steps)!=1):
        raise ValueError('Finish must follow a separate final observation')


def decide(run,decision):
    run=inside(run);state_file=run/'planner_state.json';state=json.loads(state_file.read_text())
    validate(state,decision)
    mid=state['measurement_id'];skills=MotionSkills(run,mid)
    record={**decision,'origin':'current Codex session, actual image review',
        'review_wall_seconds':time.monotonic()-state['review_started_monotonic'],
        'sim_s_before':state['observation']['robot']['elapsed_sim_s'],
        'image_evidence':{k:{'path':v['rgb'],'sha256':sha256(v['rgb'])} for k,v in state['observation']['cameras'].items()},
        'executed_steps':[]}
    file=run/'decisions'/f"decision_{state['decisions']:04}.json"
    state['decisions']+=1;state['measurement_id']=None;write_json(state_file,state)
    write_json(file,record)
    try:
        for step in decision['steps']:
            name=step['skill'];args=step.get('args',{})
            if name=='ground':
                if args['label'] in state['landmarks']:raise ValueError('Choose a new landmark label to preserve provenance')
                try:
                    if 'box' in args:
                        value=point_from_region(state['observation'],args['view'],args['pixel'],args['box'],args.get('band_m',.008))
                    else:
                        value=point_from_pixel(state['observation'],args['view'],args['pixel'],args.get('radius',2),
                            args.get('quantile',.5),args.get('depth_pixel'),args.get('max_spread_m',.03))
                except ValueError as exc:
                    record['perception_rejection']=str(exc)
                    break  # No motion may follow an uncertain measurement.
                state['landmarks'][args['label']]=value
                result=value
            elif name=='enable_wrist':
                result=skills.api.call('enable_wrist',measurement_id=mid,visual_reason=decision['visual_reason'])
                state['wrist_enabled']=True
            elif name=='finish':result=skills.api.finish()
            else:
                result=getattr(skills,name)(**resolve(args,state['landmarks']))
            record['executed_steps'].append({'skill':name,'result':result})
    except Exception as exc:
        record['execution_error']=str(exc)
        # If a skill's Python-side contract fails, preserve it as a failed
        # controller outcome even if the simulator never received an RPC.
        write_json(run/'controller_error.json',{'error':str(exc),'measurement_id':mid})
    write_json(file,record);write_json(state_file,state)
    if decision['steps'][-1]['skill']=='finish':return record
    packet=observe(run)
    packet['last_steps']=record['executed_steps']
    packet['execution_error']=record.get('execution_error')
    packet['perception_rejection']=record.get('perception_rejection')
    return packet


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--decision')
    a=p.parse_args();result=decide(a.run,json.loads(a.decision)) if a.decision else observe(a.run)
    print(json.dumps(result,ensure_ascii=False))
