"""Task-independent physical TCP/gripper probes, before evaluation starts."""
import numpy as np
from scipy.spatial.transform import Rotation
from platform_adapter.cap.client import RobotAPI
from platform_adapter.ablation.io import write_json
from platform_adapter.cross_robot.geometry import rotation, quaternion


def probe(run):
    api = RobotAPI(run)
    o = api.call('observe', views=['top', 'main'], geometry=True); mid = o['measurement_id']
    api.call('open_gripper', measurement_id=mid)
    opened = api.call('state')
    api.call('close_gripper', measurement_id=mid)
    closed = api.call('state')
    api.call('open_gripper', measurement_id=mid)
    start = api.call('state'); p = np.asarray(start['tcp_position_world_m'])
    q = start['tcp_quaternion_wxyz']
    raised = api.call('move_tcp_pose', measurement_id=mid, position_world_m=(p+[0,0,.03]).tolist(),
                      quaternion_wxyz=q, speed_m_s=.1,motion_context='empty')
    returned = api.call('move_tcp_pose', measurement_id=mid, position_world_m=p.tolist(),
                        quaternion_wxyz=q, speed_m_s=.1,motion_context='empty')
    rotated_q = quaternion(Rotation.from_rotvec([0,0,.15]).as_matrix()@rotation(q))
    rotated = api.call('move_tcp_pose', measurement_id=mid, position_world_m=p.tolist(),
                       quaternion_wxyz=rotated_q, speed_m_s=.1,motion_context='empty')
    restored = api.call('move_tcp_pose', measurement_id=mid, position_world_m=p.tolist(),
                        quaternion_wxyz=q, speed_m_s=.1,motion_context='empty')
    result = {'scope': 'Own robot, no object contact, before evaluation',
              'open_measured': opened['gripper'], 'closed_measured': closed['gripper'],
              'translation_up': raised, 'translation_return': returned,
              'rotation_fixed_tcp': rotated, 'rotation_return': restored,
              'passed': bool(opened['gripper']['is_open'] and closed['gripper']['is_closed_empty_reference']
                  and rotated['maximum_tcp_tracking_error_m'] <= .015
                  and restored['maximum_tcp_tracking_error_m'] <= .015)}
    write_json(__import__('pathlib').Path(run)/'empty_motion_probe.json', result)
    if not result['passed']: raise RuntimeError('Empty motion/gripper probe failed')
    return result
