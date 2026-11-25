"""Two sensor points align the pipette; a fresh barrel point controls transfer."""
import argparse
import json
from pathlib import Path
import numpy as np
from platform_adapter.ablation.io import write_json
from platform_adapter.modular.perception import point_from_pixel
from platform_adapter.generalization.alignment import rotation_between,hand_target_for_object_point
from platform_adapter.generalization.act import act


def transfer(run,stage,barrel_pixel,tip_pixel=None):
    run=Path(run);s=json.loads((run/'planner_state.json').read_text());o=s['observation']
    low=np.array(s['landmarks']['support_low']['point_world_m'])
    high=np.array(s['landmarks']['support_high']['point_world_m'])
    if not .05<high[2]-low[2]<.30 or not .05<np.linalg.norm(high-low)<.40:
        raise ValueError('Support measurements do not describe two nearby stand ledges; inspect pixels again')
    barrel=point_from_pixel(o,'main',barrel_pixel,radius=0)
    record={'stage':stage,'measurement_id':s['measurement_id'],'barrel':barrel,
        'support_low':low.tolist(),'support_high':high.tolist()}
    if stage=='orient':
        tip=point_from_pixel(o,'main',tip_pixel,radius=0)
        axis=np.array(tip['point_world_m'])-barrel['point_world_m']
        if not .05<np.linalg.norm(axis)<.5:raise ValueError('Invalid visible barrel/tip axis')
        v=rotation_between(axis,low-high);record.update(tip=tip,rotation_vector_rad=v)
        steps=[{'skill':'rotate','args':{'rotation_vector_rad':v}}]
        reason='Use current RGB-D barrel/tip points to align the retained pipette with the two observed stand supports.'
    else:
        final=(low+high)/2+np.array([0,0,.025])
        target=hand_target_for_object_point(o['robot'],barrel['point_world_m'],final)
        staging=list(o['robot']['hand_position_world_m']);staging[1]=target[1]
        record.update(desired_barrel_final=final.tolist(),hand_target=target,staging_hand=staging)
        contact_delta=(np.array(target)-staging).tolist()
        steps=[{'skill':'move_to','args':{'position_world_m':staging,'speed':.25,'continuous':True}},
               {'skill':'push','args':{'delta_m':contact_delta,'speed':.08,'tracking_lead_m':.01}}]
        reason='Remeasure the retained barrel after rotation. Align with the notch row at the current height, then use bounded contact motion to seat against the supports; a blocked contact endpoint is not free-space arrival.'
    write_json(run/f'visual_{stage}_{s["measurement_id"]}.json',record)
    return act(run,'continue',reason,steps)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--stage',choices=['orient','position'],required=True)
    p.add_argument('--barrel',nargs=2,type=int,required=True);p.add_argument('--tip',nargs=2,type=int)
    a=p.parse_args()
    if a.stage=='orient' and a.tip is None:p.error('Tip pixel required for orientation')
    transfer(a.run,a.stage,a.barrel,a.tip)
