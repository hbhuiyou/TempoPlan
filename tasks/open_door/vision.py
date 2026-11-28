"""Locate the rod and track a vertical door panel using calibrated RGB-D."""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.geometry import rotation
from robot_base.perception import point_from_pixel


@dataclass(frozen=True)
class DoorGeometry:
    name: str
    face_x_range: tuple[float, float]
    handle_y_range: tuple[float, float]
    handle_z_m: float
    front_to_hinge_x_m: float
    hinge_to_handle_y_m: float
    grip_inset_m: float
    panel_z_range: tuple[float, float]


# Fixed shapes of the three native Lab_001 appliances. Their translations
# and which appliance is present are recovered from the current images.
GEOMETRIES = (
    DoorGeometry("DryingBox_01", (.466, .525), (.11, .33), 1.109, .037, .498, .011, (.99, 1.34)),
    DoorGeometry("DryingBox_02", (.542, .606), (-.21, -.10), 1.197, .112, -.457, .021, (1.07, 1.35)),
    DoorGeometry("MuffleFurnace", (.383, .439), (.16, .26), 1.36, .077, .549, .016, (1.15, 1.53)),
)


@dataclass
class Door:
    geometry: DoorGeometry
    handle: np.ndarray
    hinge: np.ndarray
    face_x_m: float
    pixel: dict

    def swing(self, point, degrees):
        transform = Rotation.from_euler("z", degrees, degrees=True)
        return self.hinge + transform.apply(np.asarray(point) - self.hinge)


@dataclass
class View:
    xyz: np.ndarray
    pixels: np.ndarray


def read_view(observation, name):
    camera = observation["cameras"][name]
    rgb = cv2.imread(camera["rgb"])
    depth = np.load(camera["depth_m"], allow_pickle=False)
    if rgb is None or rgb.shape[:2] != depth.shape:
        raise ValueError(f"The {name} RGB image and depth map cannot be paired")
    rows, cols = np.where(np.isfinite(depth) & (depth > .05) & (depth < 4.))
    pixels = np.column_stack((cols, rows))
    rays = np.column_stack((pixels, np.ones(len(pixels)))) @ np.linalg.inv(camera["K"]).T
    points = rays * depth[rows, cols, None]
    xyz = points @ rotation(camera["quat_world_from_optical_wxyz"]).T + camera["position_world_m"]
    return View(xyz, pixels)


def _panel_face(xyz, shape):
    x, y, z = xyz.T
    lo, hi = shape.face_x_range
    near = x[(x > lo) & (x < hi) & (abs(y) < .29)
             & (z > shape.panel_z_range[0]) & (z < shape.panel_z_range[1])]
    if near.size < 250:
        return None
    edges = np.arange(lo, hi + .003, .003)
    counts, _ = np.histogram(near, bins=edges)
    middle = edges[np.argmax(counts)] + .0015
    inliers = near[abs(near - middle) < .003]
    return float(np.median(inliers)) if inliers.size >= 180 else None


def locate_closed_door(observation):
    view_name = "oblique"
    view = read_view(observation, view_name)
    x, y, z = view.xyz.T
    findings = []
    for shape in GEOMETRIES:
        face = _panel_face(view.xyz, shape)
        if face is None:
            continue
        low_y, high_y = shape.handle_y_range
        rod = ((x > face - .090) & (x < face - .024) & (y > low_y) & (y < high_y)
               & (abs(z - shape.handle_z_m) < .065))
        if np.count_nonzero(rod) < 50:
            continue
        surface_x = np.quantile(x[rod], .08)
        front = rod & (x < surface_x + .004)
        if np.count_nonzero(front) < 30 or np.ptp(z[front]) < .068:
            continue
        center_y = np.mean(np.quantile(y[front], [.03, .97]))
        # Use the middle of the observed rod span, then ground a real rod
        # pixel with Base on the same archived RGB-D measurement.
        candidates = np.flatnonzero(front)
        nearest = np.argmin((y[front] - center_y) ** 2 + (z[front] - shape.handle_z_m) ** 2)
        pixel = view.pixels[candidates[nearest]]
        ground = point_from_pixel(observation, view_name, pixel, radius=0)
        handle = np.array(ground["point_world_m"])
        hinge = np.array([face + shape.front_to_hinge_x_m,
                          handle[1] - shape.hinge_to_handle_y_m, handle[2]])
        findings.append((np.count_nonzero(front), Door(shape, handle, hinge, face, ground)))
    if not findings:
        raise ValueError("No supported vertical handle was visible in the current RGB-D frame")
    return max(findings, key=lambda finding: finding[0])[1]


def panel_angle(observation, door, *, maximum_deg=48):
    """Fit a signed angle using panel depth support over the visible door span."""
    shape = door.geometry
    sign = np.sign(shape.hinge_to_handle_y_m)
    angles = np.arange(-3, maximum_deg + 1, dtype=float) * sign
    t = np.deg2rad(angles)
    surface_x = door.face_x_m - door.hinge[0]
    radius = abs(shape.hinge_to_handle_y_m)
    supports = np.zeros(len(angles), dtype=int)
    for name in observation["cameras"]:
        xyz = read_view(observation, name).xyz
        x, y, z = xyz.T
        mask = ((x > .12) & (x < .70) & (z > shape.panel_z_range[0])
                & (z < shape.panel_z_range[1]) & (abs(y - door.hinge[1]) < radius * 1.2))
        dx, dy = (xyz[mask, :2] - door.hinge[:2]).T
        for i, (c, s) in enumerate(zip(np.cos(t), np.sin(t))):
            local_x = c * dx + s * dy
            local_y = sign * (-s * dx + c * dy)
            supports[i] += np.count_nonzero(
                (abs(local_x - surface_x) < .008) & (local_y > radius * .36) & (local_y < radius * .95)
            )
    peak = int(np.argmax(supports))
    if supports[peak] < 130:
        raise ValueError("The door panel could not be measured reliably")
    return float(angles[peak])
