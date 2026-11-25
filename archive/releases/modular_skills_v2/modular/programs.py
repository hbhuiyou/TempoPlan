"""Image-grounded task recipes composed from the same MotionSkills library.

Task adaptations are explicit here. The shared skill implementation never
dispatches on task names, scene prim paths, or object ground-truth positions.
"""
import argparse
import json
from pathlib import Path


def step(skill,**args):return {'skill':skill,'args':args}
def anchor(label,offset=(0,0,0)):return {'anchor':label,'offset_m':list(offset)}


def program_steps(task,stage,targets=None,landmarks=None,robot=None):
    targets=targets or {};landmarks=landmarks or {}
    if task=='pick_up_the_tube' and stage=='pickup':
        return [step('ground',label='object',**targets['object']),
            step('rotate',rotation_vector_rad=[0,-.5,0]),
            step('grasp',point_world_m=anchor('object',(0,0,-.025)),clearance_m=.05),
            step('lift',height_m=.05),step('hold',seconds=.5)]
    if task=='pick_up_the_pipette':
        if stage=='pickup':
            return [step('ground',label='object',**targets['object']),
                step('ground',label='destination',**targets['destination']),
                step('rotate',rotation_vector_rad=[0,-1,0]),
                step('grasp',point_world_m=anchor('object',(.025,0,-.035)),clearance_m=.02),
                step('lift',height_m=.035)]
        if stage=='retreat':return [step('move',delta_m=[-.095,0,.01],speed=.25)]
        if stage=='transfer':
            p=landmarks['destination']['point_world_m'];hand=robot['hand_position_world_m']
            return [step('move_to',position_world_m=[p[0]-.06,p[1],hand[2]],speed=.25)]
    if task=='close_the_centrifuge_lid':
        if stage=='ground':return [step('ground',label='lid',**targets['lid'])]
        if stage=='approach':
            p=landmarks['lid']['point_world_m'];hand=robot['hand_position_world_m']
            return [step('rotate',rotation_vector_rad=[0,-.7,0]),step('gripper',closed=True),
                step('move_to',position_world_m=[hand[0],hand[1],p[2]+.10],speed=.25,tolerance=.015),
                step('move_to',position_world_m=anchor('lid',(-.08,0,.14)),speed=.25,tolerance=.015)]
        if stage=='press':
            return [step('move',delta_m=[0,0,-.035],speed=.25),
                step('force_push',direction=[0,0,-1],force_n=35,travel_m=.20,seconds=2)]
        if stage=='settle':
            return [step('force_push',direction=[0,0,-1],force_n=35,travel_m=.12,seconds=1),
                step('hold',seconds=.3)]
    if task=='place_the_centrifuge_tube_on_the_balance':
        if stage=='pickup':
            return [step('ground',label='object',**targets['object']),
                step('ground',label='destination',**targets['destination']),
                step('grasp',point_world_m=anchor('object',(0,0,-.015)),clearance_m=.025,
                     descent_speed=.25,continuous=True),
                step('lift',height_m=.20,continuous=True),
                step('lift',height_m=.15,continuous=True)]
        if stage=='place':
            return [step('place',point_world_m=anchor('destination',(0,0,.15)),clearance_m=.20,
                         descent_speed=.25,retreat_m=.025,continuous=True),
                step('move_continuous',delta_m=[-.12,0,.03],speed=.25),step('hold',seconds=1)]
    if task=='take_out_the_petri_dish':
        if stage=='orient':
            return [step('ground',label='dish_lip',**targets['dish_lip']),
                step('rotate',rotation_vector_rad=[1.2092,-1.2092,-1.2092])]
        if stage=='grasp':
            return [step('grasp',point_world_m=anchor('dish_lip',(-.003,0,-.008)),clearance_m=.04,
                         descent_speed=.12,continuous=True,approach_direction_world=[-1,0,0])]
        if stage=='withdraw':
            return [step('lift',height_m=.015,continuous=True),
                step('move_continuous',delta_m=[-.08,0,0],speed=.15)]
        if stage=='tilt':return [step('rotate',rotation_vector_rad=[0,-.4,0])]
        if stage=='extract':
            return [step('move_continuous',delta_m=[-.16,0,-.10],speed=.15),step('hold',seconds=.5)]
    raise ValueError('Unsupported task or recipe stage')


def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--stage',required=True)
    p.add_argument('--targets',default='{}');a=p.parse_args()
    run=Path(a.run);state=json.loads((run/'planner_state.json').read_text())
    packet=json.loads((run/'observations'/state['measurement_id']/'planner_packet.json').read_text())
    result=program_steps(packet['capabilities']['instruction'],a.stage,json.loads(a.targets),
        state['landmarks'],state['observation']['robot'])
    print(json.dumps(result))


if __name__=='__main__':main()
