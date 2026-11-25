"""Locate the source and receiver rims from synchronized overhead RGB-D."""
import cv2
import numpy as np

from robot_base.geometry import rotation
from robot_base.perception import point_from_region

# The native scene places the source and receiver on opposite sides of the table.
REGIONS = {
    "source": (.03, .28, .95),
    "receiver": (-.43, -.15, .93),
}


def locate_rim(observation, role):
    camera = observation["cameras"]["overhead"]
    rgb = cv2.imread(camera["rgb"])
    depth = np.load(camera["depth_m"])
    if rgb is None or rgb.shape[:2] != depth.shape:
        raise ValueError("Synchronized overhead RGB-D is required")
    rows, cols = np.indices(depth.shape)
    rays = np.stack([cols, rows, np.ones_like(cols)], axis=-1) @ np.linalg.inv(camera["K"]).T
    rays = rays @ rotation(camera["quat_world_from_optical_wxyz"]).T
    with np.errstate(invalid="ignore"):
        points = rays * depth[..., None] + camera["position_world_m"]
    x, y, z = np.moveaxis(points, -1, 0)
    y_min, y_max, z_max = REGIONS[role]
    mask = (np.isfinite(depth) & (x > .13) & (x < .45) & (y > y_min) & (y < y_max)
            & (z > .79) & (z < z_max))
    closed = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
    candidates = [
        i for i in range(1, count)
        if 5 <= stats[i, 2] <= 85 and 5 <= stats[i, 3] <= 85 and stats[i, 4] >= 16
    ]
    if not candidates:
        raise ValueError(f"No {role} rim component in the overhead image")
    component = max(candidates, key=lambda i: stats[i, cv2.CC_STAT_AREA])
    left, upper, width, height, _ = map(int, stats[component])
    box = [max(0, left-1), max(0, upper-1),
           min(depth.shape[1], left+width+1), min(depth.shape[0], upper+height+1)]
    center = [left + (width-1)/2, upper + (height-1)/2]
    # Exclude the arm and table inside a partly occluded rim's bounding box.
    rim_depth = np.where(mask & (labels == component), depth, np.nan)
    grounded = {**observation, "cameras": {"overhead": {**camera, "depth_m": rim_depth}}}
    return point_from_region(grounded, "overhead", center, box)
