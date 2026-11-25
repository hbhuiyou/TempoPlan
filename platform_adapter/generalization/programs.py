"""Explicit new-task adaptations; sensor anchors are supplied after image review."""
from platform_adapter.modular.programs import step,anchor


def program_steps(task,stage,targets=None,landmarks=None,robot=None):
    targets=targets or {}
    if task=='pick_up_the_tube':
        if stage=='pickup':
            return [step('ground',label='tube_first',**targets['object']),
                step('rotate',rotation_vector_rad=[0,-.5,0]),
                step('grasp',point_world_m=anchor('tube_first',(0,0,-.025)),clearance_m=.05,continuous=True),
                step('lift',height_m=.05,continuous=True),step('hold',seconds=.5)]
        if stage=='retry':
            return [step('ground',label='tube_retry',**targets['object']),
                step('grasp',point_world_m=anchor('tube_retry',(0,0,-.04)),clearance_m=.05,continuous=True),
                step('lift',height_m=.05,continuous=True),step('hold',seconds=.5)]
    if task=='close_the_centrifuge_lid':
        if stage=='contact':
            return [step('ground',label='centrifuge_lid_edge',**targets['lid_tip']),
                step('rotate',rotation_vector_rad=[0,-.7,0]),
                step('gripper',closed=True),
                step('approach',point_world_m=anchor('centrifuge_lid_edge',(0,0,.015)),
                     clearance_m=.05,continuous=True),
                step('press',point_world_m=anchor('centrifuge_lid_edge',(0,0,.015)),travel_m=.001,dwell_s=0)]
        if stage=='close':
            return [step('force_push',direction=[0,0,-1],force_n=35,travel_m=.20,seconds=2)]
        if stage=='settle':
            return [step('force_push',direction=[0,0,-1],force_n=35,travel_m=.12,seconds=1),
                step('lift',height_m=.06,continuous=True),
                step('hold',seconds=.3)]
    if task=='place_the_centrifuge_tube_on_the_balance':
        from platform_adapter.modular.programs import program_steps as existing_steps
        if stage=='pickup':return existing_steps(task,stage,targets,landmarks,robot)
        if stage=='place':
            return [step('place',point_world_m=anchor('destination',(0,0,.15)),clearance_m=.10,
                         descent_speed=.25,retreat_m=.025,continuous=True),
                step('move_continuous',delta_m=[-.12,0,.03],speed=.25),step('hold',seconds=1)]
    if task=='take_out_the_petri_dish':
        from platform_adapter.modular.programs import program_steps as existing_steps
        if stage=='pickup':
            # Keep orientation and grasp in one image-grounded attempt so the
            # target is measured in this attempt rather than an earlier image.
            grasp=existing_steps(task,'grasp',targets,landmarks,robot)
            grasp[0]['args']['point_world_m']=anchor('dish_lip',(.018,0,-.008))
            return (existing_steps(task,'orient',targets,landmarks,robot)+grasp+
                    existing_steps(task,'withdraw',targets,landmarks,robot))
        if stage=='tilt':raise ValueError('Keep side-grasp orientation; use extract directly')
        if stage=='extract':
            return [step('move_continuous',delta_m=[-.16,0,.08],speed=.15),step('hold',seconds=.5)]
        return existing_steps(task,stage,targets,landmarks,robot)
    if task=='pick_up_the_pipette':
        from platform_adapter.modular.programs import program_steps as existing_steps
        return existing_steps(task,stage,targets,landmarks,robot)
    raise ValueError('New task/stage has not yet been adapted')
