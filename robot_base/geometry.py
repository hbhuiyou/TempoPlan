"""Full tool transforms and measured gripper semantics, without scene access."""
import numpy as np
from scipy.spatial.transform import Rotation


def rotation(q):
    q = np.asarray(q, float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-9:
        raise ValueError('Expected finite nonzero wxyz quaternion')
    return Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()


def quaternion(matrix):
    return Rotation.from_matrix(matrix).as_quat()[[3, 0, 1, 2]].tolist()


def tcp_from_ee(position, quat, tool):
    r = rotation(quat)
    return ((np.asarray(position) + r @ np.asarray(tool['position_m'])).tolist(),
            quaternion(r @ rotation(tool['quaternion_wxyz'])))


def ee_from_tcp(position, quat, tool):
    r = rotation(quat) @ rotation(tool['quaternion_wxyz']).T
    return ((np.asarray(position) - r @ np.asarray(tool['position_m'])).tolist(), quaternion(r))


def gripper_state(raw, opened, closed, units, tolerance=.06):
    raw, opened, closed = [np.asarray(v, float) for v in (raw, opened, closed)]
    if raw.shape != opened.shape or raw.shape != closed.shape or not np.isfinite(raw).all():
        raise ValueError('Gripper measurement shape/values invalid')
    stroke = opened - closed
    if np.any(np.abs(stroke) < 1e-8):
        raise ValueError('Uncalibrated gripper stroke')
    progress = (raw - closed) / stroke
    return {'raw_joint_positions': raw.tolist(), 'raw_joint_units': units,
            'normalized_opening_per_joint': progress.tolist(),
            'is_open': bool(np.all(np.abs(progress - 1) <= tolerance)),
            'is_closed_empty_reference': bool(np.all(np.abs(progress) <= tolerance)),
            'aperture_m': None, 'holding_confirmed': False}


def deproject(uv, depth_m, K, position, quat_wxyz):
    K = np.asarray(K, float)
    uv = np.asarray(uv, float)
    if K.shape != (3, 3) or uv.shape != (2,) or not np.isfinite(K).all() or not np.isfinite(uv).all():
        raise ValueError("Invalid camera calibration/pixel")
    if not np.isfinite(depth_m) or depth_m <= 0:
        raise ValueError("Depth must be finite and positive")
    return np.asarray(position) + rotation(quat_wxyz) @ (np.linalg.solve(K, [*uv, 1.]) * depth_m)
