"""RGB-D beaker localization and image-based lift checks."""
import cv2
import numpy as np

from robot_base.geometry import rotation
from robot_base.perception import point_from_region


def locate_beaker(observation):
    view = "overhead"
    camera = observation["cameras"][view]
    rgb = cv2.imread(camera["rgb"])
    depth = np.load(camera["depth_m"])
    if rgb is None or rgb.shape[:2] != depth.shape:
        raise ValueError("Synchronized overhead RGB and depth are required")
    h, w = depth.shape
    v, u = np.indices((h, w))
    optical_rays = np.stack([u, v, np.ones_like(u)], axis=-1) @ np.linalg.inv(camera["K"]).T
    world_rays = optical_rays @ rotation(camera["quat_world_from_optical_wxyz"]).T
    with np.errstate(invalid="ignore"):
        world = world_rays * depth[..., None] + camera["position_world_m"]
    x, y, z = np.moveaxis(world, -1, 0)
    height = (.77, .92)
    mask = (np.isfinite(depth) & (x > .14) & (x < .40) & (abs(y) < .20) &
            (z > height[0]) & (z < height[1]))
    # Join nearby rim samples while keeping unrelated image components separate.
    joined = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    count, _, stats, _ = cv2.connectedComponentsWithStats(joined)
    candidates = [i for i in range(1, count)
                  if 5 <= stats[i, cv2.CC_STAT_WIDTH] <= 70
                  and 5 <= stats[i, cv2.CC_STAT_HEIGHT] <= 70
                  and stats[i, cv2.CC_STAT_AREA] >= 15]
    if not candidates:
        raise ValueError("No beaker-sized depth component in the observation")
    component = max(candidates, key=lambda i: stats[i, cv2.CC_STAT_AREA])
    x0, y0, width, hgt, _ = stats[component]
    x0, y0 = max(0, x0 - 1), max(0, y0 - 1)
    box = [int(x0), int(y0), min(w, int(x0 + width + 3)), min(h, int(y0 + hgt + 3))]
    rim_center = [(box[0] + box[2] - 1) / 2, (box[1] + box[3] - 1) / 2]
    return point_from_region(observation, view, rim_center, box)


def held_beaker(observation, *, cup_down_world=None):
    """Detect a visible body along the cup axis in the oblique RGB-D view."""
    camera = observation["cameras"]["camera_1"]
    rgb = cv2.imread(camera["rgb"])
    depth = np.load(camera["depth_m"])
    v, u = np.indices(depth.shape)
    optical_rays = np.stack([u, v, np.ones_like(u)], axis=-1) @ np.linalg.inv(camera["K"]).T
    with np.errstate(invalid="ignore"):
        points = ((optical_rays @ rotation(camera["quat_world_from_optical_wxyz"]).T)
                  * depth[..., None] + camera["position_world_m"])
    if rgb is None or rgb.shape[:2] != depth.shape:
        raise ValueError("Held-object check requires the current oblique RGB-D image")
    tcp = np.asarray(observation["tcp_pose"]["position_world_m"])
    delta = points - tcp
    if cup_down_world is None:
        axial = -delta[..., 2]
        radial = np.linalg.norm(delta[..., :2], axis=-1)
    else:
        axial = delta @ cup_down_world
        radial = np.linalg.norm(delta - axial[..., None] * cup_down_world, axis=-1)
    mask = (radial <= .048) & (axial >= .025) & (axial <= .10)
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    if count < 2 or not np.any((stats[1:, cv2.CC_STAT_AREA] >= 8)
                               & (stats[1:, cv2.CC_STAT_HEIGHT] >= 3)):
        raise ValueError("No visible beaker body below the gripper")
    return np.median(points[mask], axis=0)
