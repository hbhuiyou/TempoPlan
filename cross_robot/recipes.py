"""Common task program: no robot identity, joints, geometry or target truth."""
import numpy as np
from scipy.spatial.transform import Rotation
from cross_robot.geometry import quaternion


TASK = 'pick_up_the_tube'
PARAMETERS = {'approach_tilt_rad': .65, 'clearance_m': .05, 'grasp_below_rim_m': .025,
              'retry_below_rim_m': .04, 'proof_lift_m': .05,
              'hold_s': .5, 'transit_speed_m_s': .25,
              'descent_speed_m_s': .12, 'max_attempts': 2}


def grasp_orientation():
    # Canonical TCP +x closes along world -y; +z approaches downward,
    # tilted by the shared task parameter toward world +x. Independent of the robot EE frame.
    world_from_tool = (Rotation.from_rotvec([0, -PARAMETERS['approach_tilt_rad'], 0]).as_matrix()
                       @ np.diag([1, -1, -1])
                       @ Rotation.from_rotvec([0, 0, np.pi/2]).as_matrix())
    return quaternion(world_from_tool)


def pickup_commands(rim, current_tcp, retry=False):
    p = dict(PARAMETERS)
    grasp = np.asarray(rim, float) + [0, 0, -(p['retry_below_rim_m'] if retry else p['grasp_below_rim_m'])]
    approach = grasp + [0, 0, p['clearance_m']]
    high = np.asarray(current_tcp, float).copy(); high[2] = approach[2]
    return [
        {'op': 'ensure_open'},
        {'op': 'pose', 'position': high.tolist(), 'speed': p['transit_speed_m_s']},
        {'op': 'pose', 'position': high.tolist(), 'quaternion': grasp_orientation(), 'speed': p['transit_speed_m_s']},
        {'op': 'pose', 'position': [float(approach[0]), float(approach[1]), float(high[2])], 'speed': p['transit_speed_m_s']},
        {'op': 'pose', 'position': approach.tolist(), 'speed': p['transit_speed_m_s']},
        {'op': 'pose', 'position': grasp.tolist(), 'speed': p['descent_speed_m_s']},
        {'op': 'close'},
        {'op': 'translate', 'delta': [0, 0, p['proof_lift_m']], 'speed': p['transit_speed_m_s']},
        {'op': 'hold', 'seconds': p['hold_s']},
    ]
