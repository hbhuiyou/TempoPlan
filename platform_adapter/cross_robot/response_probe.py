"""Measure the same own-TCP up/return response empty and visually loaded.

The caller must review the initial and final images. A motion pass does not
automatically certify that a held object stayed stable.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from platform_adapter.cap.client import RobotAPI
from platform_adapter.ablation.io import write_json
from platform_adapter.cap.equipment import ROOT


def response_probe(run,load_state,origin_from=None):
    run=Path(run).resolve();api=RobotAPI(run)
    if load_state not in {'empty','visually_held'}:raise ValueError('Explicit empty or visually_held context required')
    if load_state=='visually_held':
        controller=json.loads((run/'controller_state.json').read_text())
        if not controller.get('attempts') or controller['attempts'][-1].get('verdict')!='held':
            raise ValueError('Review and record held image before loaded probe')
    o=api.call('observe',views=['top','main'],geometry=True);mid=o['measurement_id']
    s=api.call('state')
    if load_state=='empty' and not s['gripper']['is_open']:raise ValueError('Measured open gripper required for empty probe')
    if origin_from:
        source=Path(origin_from).resolve()
        if not source.is_relative_to(ROOT):raise ValueError('Reference must stay inside project')
        reference=json.loads(source.read_text())
        api.call('move_tcp_pose',measurement_id=mid,position_world_m=reference['origin_tcp_position_m'],
            quaternion_wxyz=reference['origin_tcp_quaternion_wxyz'],speed_m_s=.1,motion_context=load_state)
        s=api.call('state')
        # Use the same requested absolute pose, rather than absorb small
        # positioning error into a different benchmark path.
        p=np.asarray(reference['origin_tcp_position_m']);q=reference['origin_tcp_quaternion_wxyz']
    else:p=np.asarray(s['tcp_position_world_m']);q=s['tcp_quaternion_wxyz']
    rows=[]
    for name,target in [('up_1cm',p+[0,0,.01]),('return',p)]:
        r=api.call('move_tcp_pose',measurement_id=mid,position_world_m=target.tolist(),
            quaternion_wxyz=q,speed_m_s=.05,motion_context=load_state)
        image=api.call('observe',views=['top','main'],geometry=True)
        rows.append({'name':name,'result':r,'observation':image['measurement_id']})
    api.call('hold',measurement_id=mid,seconds=.25)
    final=api.call('observe',views=['top','main'],geometry=True)
    record={'load_state':load_state,'origin_tcp_position_m':p.tolist(),'origin_tcp_quaternion_wxyz':q,
        'initial_robot':s,'responses':rows,'initial_observation':mid,'final_observation':final['measurement_id'],
        'motion_passed':all(x['result']['maximum_tcp_tracking_error_m']<=.04 and
            x['result']['endpoint_error_m']<=.015 and x['result']['orientation_error_rad']<=.08 for x in rows),
        'load_stability_verified':False,'post_probe_visual_verdict':'required',
        'scope':'Own measured TCP response. Empty requires open gripper and reviewed scene; loaded requires prior held assessment and a new final visual assessment.'}
    write_json(run/f'response_{load_state}.json',record)
    return {'record':str(run/f'response_{load_state}.json'),'motion_passed':record['motion_passed'],
        'final_observation':final['measurement_id'],'images':{v:c['rgb'] for v,c in final['cameras'].items()}}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',required=True)
    p.add_argument('--load-state',choices=['empty','visually_held'],required=True)
    p.add_argument('--origin-from');a=p.parse_args()
    print(json.dumps(response_probe(a.run,a.load_state,a.origin_from),ensure_ascii=False))


if __name__=='__main__':main()
