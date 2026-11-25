"""New task programs consume current-image points and own robot pose only."""
import numpy as np
from scipy.spatial.transform import Rotation
from cross_robot.geometry import quaternion,rotation


def side_orientation(downward_pitch=.55):
    # Close along world-y; approach from the front with a downward component.
    return quaternion(Rotation.from_rotvec([0,downward_pitch,0]).as_matrix()
                      @np.array([[0,0,1],[-1,0,0],[0,-1,0]],float))


def pose(position,orientation=None,speed=.18,context='unknown'):
    command={'op':'move_tcp_pose','position_world_m':list(position),'speed_m_s':speed,'motion_context':context}
    if orientation is not None:command['quaternion_wxyz']=list(orientation)
    return command


def pipette_pickup(body_surface,center_offset=(0,.012,0),clearance=.07):
    # Offset estimates the cylinder centre from its visible front surface;
    # it is task geometry, not an absolute scene coordinate.
    grip=np.asarray(body_surface)+center_offset
    orient=side_orientation();w,x,y,z=orient
    approach=Rotation.from_quat([x,y,z,w]).as_matrix()[:,2]
    return [pose(grip-approach*clearance,orient,context='empty'),
            pose(grip,speed=.10,context='empty'),{'op':'close_gripper'},
            pose(grip+[0,0,.045],speed=.12,context='contact_possible')]


def translate_from_state(robot,delta,speed=.15,context='visually_held'):
    return pose(np.asarray(robot['tcp_position_world_m'])+delta,speed=speed,context=context)


def align_pipette_with_gap(robot,button_point,gap_point,release_head_clearance=.065):
    tcp=np.asarray(robot['tcp_position_world_m']);button=np.asarray(button_point);gap=np.asarray(gap_point)
    high=tcp+[gap[0]-button[0],gap[1]-button[1],0]
    release=high+[0,0,gap[2]+release_head_clearance-button[2]]
    return [pose(high,speed=.12,context='visually_held'),
            pose(release,speed=.06,context='visually_held')]


def petri_pickup(front_rim,roll_rad=0.,pitch_rad=0.,inset_m=.020):
    # Vertical closing direction pinches the upper/lower surfaces of the rim;
    # enter20mm behind the observed overhanging front edge.
    matrix=(Rotation.from_rotvec([0,pitch_rad,0]).as_matrix()
            @np.array([[0,0,1],[0,1,0],[-1,0,0]],float)
            @Rotation.from_rotvec([0,0,roll_rad]).as_matrix())
    orientation=quaternion(matrix)
    grip=np.asarray(front_rim)+[inset_m,0,-.008]
    return [pose(grip-matrix[:,2]*.060,orientation,speed=.18,context='empty'),
            pose(grip,speed=.08,context='empty'),{'op':'close_gripper'}]


def petri_outside_descent(robot,opening_base,stand_off=.19,tilt_rad=.35):
    floor=np.asarray(opening_base);tcp=np.asarray(robot['tcp_position_world_m'])
    high=np.array([floor[0]-stand_off,floor[1],tcp[2]])
    orient=quaternion(Rotation.from_rotvec([0,tilt_rad,0]).as_matrix()
                      @rotation(robot['tcp_quaternion_wxyz']))
    low=high.copy();low[2]=floor[2]+.12
    return [pose(high,orient,speed=.18,context='visually_held'),
            pose(low,orient,speed=.12,context='visually_held')]


def carry_object_point(robot,observed_point,desired_point,speed=.12):
    target=np.asarray(robot['tcp_position_world_m'])+np.asarray(desired_point)-np.asarray(observed_point)
    return pose(target,speed=speed,context='visually_held')


def water_bath_pickup(handle_top,orientation,depth_below_top=.020,clearance=.070):
    """Pinch a cylindrical knob using current RGB-D and calibrated TCP."""
    grip=np.asarray(handle_top)+[0,0,-depth_below_top]
    approach=rotation(orientation)[:,2]
    return [pose(grip-approach*clearance,orientation,speed=.17,context='empty'),
            pose(grip,orientation,speed=.08,context='empty'),{'op':'close_gripper'},
            pose(grip+[0,0,.060],orientation,speed=.12,context='contact_possible')]
