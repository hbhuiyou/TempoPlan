"""Experiment-only descriptors; no task/controller edits for another robot."""
import json
from pathlib import Path
import re
import numpy as np


def enable_experimental_robot(robot_id, descriptor=None):
    if descriptor:
        return register_descriptor(robot_id,descriptor)
    if robot_id != 'ur5e':
        return {}
    from Robot.robot_registry import ROBOT_REGISTRY, UR5E_SPEC
    # UR5e is defined upstream but disabled in its public registry. Activate
    # that exact spec only in this experiment process, without editing Pipette.
    ROBOT_REGISTRY['ur5e'] = UR5E_SPEC
    return {}


def register_descriptor(robot_id, path):
    from dataclasses import asdict
    from Robot.robot_registry import ROBOT_REGISTRY, RobotSpec, ActuatorGroupSpec
    from Robot.camera_spec import CameraSpec
    from platform_adapter.cap.equipment import ROOT
    path=Path(path).resolve()
    if not path.is_relative_to(ROOT): raise ValueError('Robot descriptor must be inside project')
    document=json.loads(path.read_text());data=dict(document['robot_spec'])
    if robot_id!=data['robot_id'] or not re.fullmatch('[a-z0-9_]+',robot_id):
        raise ValueError('Robot descriptor ID mismatch')
    for field in ['default_root_pos','default_root_rot','gripper_probe_body_patterns',
                  'gripper_actuator_names','gripper_open_pos','gripper_close_pos']:
        if isinstance(data.get(field),list): data[field]=tuple(data[field])
    for field in ['wrist_camera','main_camera','top_camera']:
        if not data.get(field):continue
        c=dict(data[field])
        for key in ['translation','rotation_xyz']:
            if isinstance(c.get(key),list):c[key]=tuple(c[key])
        data[field]=CameraSpec(**c)
    groups=[]
    for group in data.get('actuator_groups',[]):
        group=dict(group)
        groups.append(ActuatorGroupSpec(**group))
    data['actuator_groups']=tuple(groups)
    spec=RobotSpec(**data)
    if not np.isfinite(spec.default_root_pos).all() or not np.isfinite(spec.default_root_rot).all():
        raise ValueError('Nonfinite robot mounting pose')
    if len(spec.default_root_pos)!=3 or len(spec.default_root_rot)!=4 or np.linalg.norm(spec.default_root_rot)<1e-9:
        raise ValueError('Invalid robot mounting pose')
    re.compile(spec.arm_joint_pattern);re.compile(spec.gripper_joint_pattern);re.compile(spec.ee_body_pattern)
    if robot_id in ROBOT_REGISTRY and asdict(ROBOT_REGISTRY[robot_id])!=asdict(spec):
        raise ValueError('Descriptor cannot silently replace an existing robot spec')
    profile=dict(document.get('control_profile',{}))
    unknown=set(profile)-{'gravity_feedforward_fraction','gravity_feedforward_limit_nm',
                         'joint_position_gain_scale','joint_velocity_gain_scale',
                         'gripper_position_gain_scale','gripper_velocity_gain_scale','gripper_effort_limit'}
    if unknown:raise ValueError('Unknown controller settings: '+str(unknown))
    fraction=float(profile.get('gravity_feedforward_fraction',.4))
    torque=float(profile.get('gravity_feedforward_limit_nm',20.))
    if not .05<=fraction<=.8 or not 0<torque<=100 or not np.isfinite(torque):
        raise ValueError('Invalid bounded gravity feedforward settings')
    position_scale=float(profile.get('joint_position_gain_scale',1.))
    velocity_scale=float(profile.get('joint_velocity_gain_scale',1.))
    if not 1<=position_scale<=8 or not 1<=velocity_scale<=5:
        raise ValueError('Invalid bounded drive gain scales')
    grip_position=float(profile.get('gripper_position_gain_scale',1.))
    grip_velocity=float(profile.get('gripper_velocity_gain_scale',1.))
    grip_effort=profile.get('gripper_effort_limit')
    if not .0001<=grip_position<=1. or not .0001<=grip_velocity<=1.:
        raise ValueError('Invalid bounded gripper gain scales')
    if grip_effort is not None and not .1<=float(grip_effort)<=100.:
        raise ValueError('Invalid gripper native effort cap')
    ROBOT_REGISTRY[robot_id]=spec
    return {'gravity_feedforward_fraction':fraction,'gravity_feedforward_limit_nm':torque,
            'joint_position_gain_scale':position_scale,'joint_velocity_gain_scale':velocity_scale,
            'gripper_position_gain_scale':grip_position,'gripper_velocity_gain_scale':grip_velocity,
            **({'gripper_effort_limit':float(grip_effort)} if grip_effort is not None else {})}
