"""Metres, radians, wxyz quaternions; optical camera axes: right/down/forward."""
import numpy as np


def rotation(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-9:
        raise ValueError("Invalid wxyz quaternion")
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def deproject(uv, depth_m, K, position, quat_wxyz):
    K = np.asarray(K, float)
    uv = np.asarray(uv, float)
    if K.shape != (3, 3) or uv.shape != (2,) or not np.isfinite(K).all() or not np.isfinite(uv).all():
        raise ValueError("Invalid camera calibration/pixel")
    if not np.isfinite(depth_m) or depth_m <= 0:
        raise ValueError("Depth must be finite and positive")
    return np.asarray(position) + rotation(quat_wxyz) @ (np.linalg.solve(K, [*uv, 1.]) * depth_m)


def vector3(value, limit):
    v = np.asarray(value, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) > limit + 1e-9:
        raise ValueError(f"Expected finite xyz vector with norm <= {limit}")
    return v
