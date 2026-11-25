"""Explicit new-task adaptations; sensor anchors are supplied after image review."""
from platform_adapter.modular.programs import step,anchor
from platform_adapter.generalization.alignment import hand_target_for_object_point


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
    if task=='grasp_erlenmeyer_flask_from_orbital_shaker':
        if stage=='pickup':
            return [step('ground',label='flask_neck',**targets['flask_neck']),
                step('move_continuous',delta_m=[.20,0,.10],speed=.25),
                step('grasp',point_world_m=anchor('flask_neck',(0,0,-.02)),clearance_m=.05,continuous=True,
                     approach_direction_world=[-1,0,0]),
                step('lift',height_m=.07,continuous=True)]
        if stage=='retry':
            return [step('ground',label='flask_neck_retry',**targets['flask_neck']),
                step('grasp',point_world_m=anchor('flask_neck_retry',(0,0,-.035)),clearance_m=.05,continuous=True,
                     approach_direction_world=[-1,0,0]),
                step('lift',height_m=.07,continuous=True)]
        if stage=='hold':return [step('hold',seconds=1.2)]
    if task=='place_the_petri_dish':
        if stage=='pickup':
            return [step('ground',label='dish_lip',**targets['dish_lip']),
                step('ground',label='rack_support',**targets['rack_support']),
                *([step('ground',label='opening_floor',**targets['opening_floor'])] if 'opening_floor' in targets else []),
                step('rotate',rotation_vector_rad=[1.2092,-1.2092,-1.2092]),
                step('grasp',point_world_m=anchor('dish_lip',(.018,0,-.008)),clearance_m=.04,
                     descent_speed=.12,continuous=True,approach_direction_world=[-1,0,0]),
                step('lift',height_m=.035,continuous=True)]
        if stage=='release':
            return [step('gripper',closed=False),
                step('move_continuous',delta_m=[-.08,0,.025],speed=.20)]
        if stage=='place':
            support=targets['support_world_m']
            desired=[support[0],support[1],support[2]+.015]
            robot=targets['robot']
            final=hand_target_for_object_point(robot,targets['object_point_world_m'],desired)
            staging=[final[0],final[1],robot['hand_position_world_m'][2]]
            return [step('move_to',position_world_m=staging,speed=.20,continuous=True),
                step('push',delta_m=[0,0,final[2]-staging[2]],speed=.04,tracking_lead_m=.01)]
        if stage=='outside':
            robot=targets['robot'];floor=targets['support_world_m']
            desired=[floor[0]+.05,floor[1],floor[2]+.025]
            final=hand_target_for_object_point(robot,targets['object_point_world_m'],desired)
            hand=robot['hand_position_world_m']
            return [step('move_to',position_world_m=[hand[0],final[1],final[2]+.04],speed=.25,continuous=True)]
        if stage=='insert':
            robot=targets['robot'];floor=targets['support_world_m']
            desired=[floor[0]+.05,floor[1],floor[2]+.025]
            final=hand_target_for_object_point(robot,targets['object_point_world_m'],desired)
            hand=robot['hand_position_world_m']
            return [step('push',delta_m=[final[0]-hand[0],final[1]-hand[1],final[2]-hand[2]],speed=.08,tracking_lead_m=.01)]
        if stage=='settle_check':return [step('hold',seconds=.6)]
        if stage=='tilt':return [step('rotate',rotation_vector_rad=[0,.4,0])]
    if task=='place_the_pipette_on_the_pipette_stand':
        if stage=='pickup':
            return [step('ground',label='pipette_head',**targets['pipette_head']),
                step('ground',label='support_low',**targets['support_low']),
                step('ground',label='support_high',**targets['support_high']),
                step('rotate',rotation_vector_rad=[0,-.7,0]),
                step('grasp',point_world_m=anchor('pipette_head',(.02,0,-.04)),clearance_m=.025,continuous=True),
                step('lift',height_m=.035,continuous=True),
                step('move_continuous',delta_m=[-.08,0,.015],speed=.25)]
        if stage=='release':
            return [step('gripper',closed=False),step('move_continuous',delta_m=[-.08,0,.06],speed=.25)]
        if stage=='settle_check':return [step('hold',seconds=.6)]
    if task=='open_the_water_bath_lid':
        if stage=='pickup':
            return [step('ground',label='handle',**targets['handle']),
                step('rotate',rotation_vector_rad=[0,-.5,0]),
                step('grasp',point_world_m=anchor('handle',(0,0,-.015)),clearance_m=.045,continuous=True),
                step('move_continuous',delta_m=[-.08,0,.04],speed=.15)]
        if stage=='remove':
            return [step('move_continuous',delta_m=[-.26,0,.10],speed=.20),step('hold',seconds=.4)]
        if stage=='retry':
            return [step('ground',label='handle_retry',**targets['handle']),
                step('grasp',point_world_m=anchor('handle_retry',(0,0,-.04)),clearance_m=.045,continuous=True),
                step('move_continuous',delta_m=[-.06,0,.045],speed=.12)]
    if task=='close_the_spectrophotometer':
        if stage=='clear_view':
            return [step('move_continuous',delta_m=[-.10,0,.10],speed=.20)]
        if stage=='contact':
            return [step('ground',label='lid_tip',**targets['lid_tip']),
                step('gripper',closed=True),
                step('approach',point_world_m=anchor('lid_tip'),clearance_m=.04,continuous=True),
                step('press',point_world_m=anchor('lid_tip'),travel_m=.001,dwell_s=0)]
        if stage=='close':
            return [step('force_push',direction=[1,0,-1],force_n=35,travel_m=.14,seconds=1.8),
                step('force_push',direction=[0,0,-1],force_n=35,travel_m=.08,seconds=1.),
                step('lift',height_m=.06,continuous=True),step('hold',seconds=.6)]
    if task=='take_the_centrifuge_tube_from_the_balance':
        if stage=='pickup':
            return [step('ground',label='tube',**targets['tube']),
                step('grasp',point_world_m=anchor('tube',(0,0,-.025)),clearance_m=.04,continuous=True),
                step('lift',height_m=.045,continuous=True)]
        if stage=='remove':
            # Original task requires carrying away in +Y and below the initial height.
            return [step('move_continuous',delta_m=[0,.28,0],speed=.20),
                step('move_continuous',delta_m=[0,0,-.18],speed=.15),step('hold',seconds=1.3)]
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
