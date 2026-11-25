"""Initial RGB-only tube recognition; depth used only after selecting pixels.

Scene-specific appearance prior (blue rack, pale tube) is fixed in code. No
segmentation IDs, scene paths, object poses or randomization offsets are used.
"""
import cv2
import numpy as np
from PIL import Image
from cap.geometry import deproject


def largest(mask, minimum):
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
    if n <= 1:
        raise ValueError('No visual candidate')
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[i, cv2.CC_STAT_AREA] < minimum:
        raise ValueError('Visual candidate too small')
    return labels == i


def locate(observation, camera='top'):
    c = observation['cameras'][camera]
    rgb = np.array(Image.open(c['rgb']), dtype=float)
    depth = np.load(c['depth_m'], allow_pickle=False)
    r, g, b = rgb.transpose(2, 0, 1)
    rack = largest((b-r > 15) & (b-g > 10) & (r > 40), 200)
    yy, xx = np.nonzero(rack)
    roi = np.zeros(rack.shape, dtype=bool)
    roi[yy.min():yy.max()+1, xx.min():xx.max()+1] = True
    pale = (np.min(rgb, axis=2) > 165) & (np.ptp(rgb, axis=2) < 30)
    tube = largest(roi & pale, 15)
    valid = tube & np.isfinite(depth) & (depth > .01) & (depth < 5)
    y, x = np.nonzero(valid)
    if len(x) < 10:
        raise ValueError('Not enough valid tube depth pixels')
    points = np.array([deproject([u, v], float(depth[v, u]), c['K'],
                       c['position_world_m'], c['quat_world_from_optical_wxyz']) for u, v in zip(x, y)])
    rim = points[points[:, 2] >= np.percentile(points[:, 2], 95) - .008]
    return {'measurement_id': observation['measurement_id'], 'camera': camera,
            'pixel_uv': [float(np.median(x)), float(np.median(y))],
            'depth_m': float(np.median(depth[valid])),
            'point_world_m': np.median(points, axis=0).tolist(),
            'z95_world_m': float(np.percentile(points[:, 2], 95)),
            'rim_point_world_m': np.median(rim, axis=0).tolist(),
            'valid_pixels': len(x), 'bbox_xyxy': [int(x.min()), int(y.min()), int(x.max()), int(y.max())]}
