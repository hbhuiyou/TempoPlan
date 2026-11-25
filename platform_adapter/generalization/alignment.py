"""Sensor-point geometry for orienting and transferring a visually held object."""
import math
import numpy as np


def vector(value):
    v=np.asarray(value,float)
    if v.shape!=(3,) or not np.isfinite(v).all():raise ValueError('Expected finite world-frame 3-vector')
    return v


def rotation_between(source_axis,target_axis):
    a=vector(source_axis);b=vector(target_axis)
    if min(np.linalg.norm(a),np.linalg.norm(b))<1e-8:raise ValueError('Axis cannot be zero')
    a=a/np.linalg.norm(a);b=b/np.linalg.norm(b)
    cross=np.cross(a,b);s=float(np.linalg.norm(cross));c=float(np.clip(a@b,-1,1))
    if s<1e-8:
        if c>0:return [0.,0.,0.]
        basis=np.eye(3)[int(np.argmin(np.abs(a)))];axis=np.cross(a,basis)
        return (axis/np.linalg.norm(axis)*math.pi).tolist()
    return (cross/s*math.atan2(s,c)).tolist()


def hand_target_for_object_point(robot,observed_object_point,desired_object_point):
    # Translation after orientation is fixed; remeasure after every rotation.
    return (vector(robot['hand_position_world_m'])+vector(desired_object_point)-vector(observed_object_point)).tolist()
