"""Public CAD chain, never queries simulator task joints or target sites.

Angles are proposed commands, not measurements. RGB-D anchoring is required.
"""
import numpy as np
from scipy.spatial.transform import Rotation
from robot_base.geometry import rotation, quaternion


def transform(p, q):
    t = np.eye(4)
    t[:3, :3] = rotation(q)
    t[:3, 3] = p
    return t


def hinge(point, angle):
    a = np.eye(4)
    a[:3, :3] = Rotation.from_rotvec([-angle, 0, 0]).as_matrix()
    return transform(point, [1, 0, 0, 0]) @ a @ transform(-np.asarray(point), [1, 0, 0, 0])


def lever(lid, latch):
    body = transform([.0121555, 0, .92135156], [.70710678, 0, 0, -.70710678])
    cover = transform([0, -.11407998, .14201831], [0, 0, -.15695801, .98760528])
    handle = transform([.00000001, .02497296, .01787273], [.99983132, .01836635, 0, 0])
    tip = transform([.00000558, .10147841, .10633726], [.95760974, .28806872, 0, 0])
    pose = (body @ cover @ hinge([-.07835153, .00491715, -.02499539], lid)
            @ handle @ hinge([.05808487, .02498769, .04570046], latch) @ tip)
    return pose[:3, 3], quaternion(pose[:3, :3])
