"""Shared candidate generation for top-only, main-only and top+main conditions.

Only RGB, depth and camera calibration enter this module. No evaluator,
layout, object transforms or privileged segmentation are imported.
"""
import cv2
import numpy as np
from PIL import Image
from cap.geometry import rotation
from ablation.io import load_depth

PARAMETERS = {'blue_rg_difference': 5, 'blue_bg_difference': 3,
              'minimum_rack_area': 200, 'minimum_object_area': 15,
              'minimum_protrusion_m': .015, 'rim_band_m': .008,
              'pair_max_distance_m': .040, 'pair_max_z_difference_m': .020}


def project(point, camera):
    R = rotation(camera['quat_world_from_optical_wxyz'])
    p = R.T @ (np.asarray(point) - camera['position_world_m'])
    if p[2] <= 0:
        raise ValueError('Point is behind camera')
    q = np.asarray(camera['K']) @ p
    return q[:2] / q[2]


def points_from_pixels(x, y, depth, camera):
    K = np.asarray(camera['K'], dtype=float)
    z = depth[y, x]
    p = np.stack([(x-K[0, 2])/K[0, 0]*z, (y-K[1, 2])/K[1, 1]*z, z], axis=1)
    return p @ rotation(camera['quat_world_from_optical_wxyz']).T + camera['position_world_m']


def candidates(observation, name):
    camera = observation['cameras'][name]
    rgb = np.asarray(Image.open(camera['rgb']), dtype=float)
    depth = load_depth(camera['depth_m'])
    if depth.shape != rgb.shape[:2]:
        raise ValueError('RGB/depth shape mismatch')
    K = np.asarray(camera['K'], float)
    if K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0:
        raise ValueError('Invalid camera intrinsics')
    R = rotation(camera['quat_world_from_optical_wxyz'])
    ygrid, xgrid = np.indices(depth.shape)
    valid = np.isfinite(depth) & (depth > .01) & (depth < 5)
    world_z = depth * (R[2, 0]*(xgrid-K[0, 2])/K[0, 0] +
                       R[2, 1]*(ygrid-K[1, 2])/K[1, 1] + R[2, 2]) + camera['position_world_m'][2]
    if valid.sum() < 100:
        raise ValueError('Not enough valid depth')
    floor = float(np.percentile(world_z[valid], 10))
    r, g, b = rgb.transpose(2, 0, 1)
    blue = (b-r > PARAMETERS['blue_rg_difference']) & (b-g > PARAMETERS['blue_bg_difference']) & (r > 30)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(blue.astype(np.uint8), 8)
    racks = []
    height, width = depth.shape
    for i in range(1, count):
        x, y, w, h, area = map(int, stats[i])
        mask = (labels == i) & valid
        if area < PARAMETERS['minimum_rack_area'] or mask.sum() < 100:
            continue
        if x <= 0 or y <= 0 or x+w >= width or y+h >= height:
            continue
        if float(np.median(world_z[mask])) < floor + .05:
            continue
        racks.append((area, i))
    if not racks:
        raise ValueError(f'{name}: no rack candidate above observed support/background')
    _, i = max(racks)
    x, y, w, h, _ = map(int, stats[i])
    rack_top = float(np.percentile(world_z[(labels == i) & valid], 95))
    roi = np.zeros(depth.shape, bool)
    roi[max(0, y-4):min(height, y+h+4), max(0, x-4):min(width, x+w+4)] = True
    pale = roi & (rgb.min(axis=2) > 165) & (np.ptp(rgb, axis=2) < 30)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(pale.astype(np.uint8), 8)
    output = []
    for i in range(1, count):
        x, y, w, h, area = map(int, stats[i])
        if area < PARAMETERS['minimum_object_area']:
            continue
        yy, xx = np.nonzero((labels == i) & valid)
        if len(xx) < 10:
            continue
        points = points_from_pixels(xx, yy, depth, camera)
        top = float(np.percentile(points[:, 2], 99))
        if top < rack_top + PARAMETERS['minimum_protrusion_m']:
            continue
        rim = points[points[:, 2] >= top-PARAMETERS['rim_band_m']]
        if len(rim) < 5:
            continue
        center = np.median(rim, axis=0)
        output.append({'camera': name, 'candidate_id': i, 'point_world_m': center.tolist(),
                       'bbox_xyxy': [x, y, x+w-1, y+h-1], 'valid_pixels': len(xx),
                       'rim_pixels': len(rim), 'upper_z_m': top, 'rack_upper_z_m': rack_top,
                       'protrusion_m': top-rack_top,
                       'score': float(np.log1p(len(rim)) + min(top-rack_top, .3)*10)})
    if not output:
        raise ValueError(f'{name}: no pale target protruding above observed rack')
    return sorted(output, key=lambda c: c['score'], reverse=True)


def locate(observation, mode):
    allowed = {'top': ['top'], 'main': ['main'], 'top_main': ['top', 'main']}[mode]
    if set(observation['cameras']) != set(allowed):
        raise ValueError('Perception must receive exactly the declared camera subset')
    views = {name: candidates(observation, name) for name in allowed}
    measurement = {'measurement_id': observation['measurement_id'], 'mode': mode,
                   'cameras_used': allowed, 'candidates': views, 'parameters': PARAMETERS}
    if len(allowed) == 1:
        selected = views[allowed[0]][0]
        measurement.update(rim_point_world_m=selected['point_world_m'], selected=selected)
        return measurement
    pairs = []
    for a in views['top']:
        for b in views['main']:
            pa, pb = np.array(a['point_world_m']), np.array(b['point_world_m'])
            distance, dz = float(np.linalg.norm(pa-pb)), abs(float(pa[2]-pb[2]))
            if distance > PARAMETERS['pair_max_distance_m'] or dz > PARAMETERS['pair_max_z_difference_m']:
                continue
            # Same physical rim can expose different surface points per view.
            # Check the projected point against the candidate extent, not a
            # naive equality of the two visible-surface pixel centroids.
            inliers = True
            for point, name, candidate in [(pa, 'main', b), (pb, 'top', a)]:
                uv = project(point, observation['cameras'][name])
                x0, y0, x1, y1 = candidate['bbox_xyxy']
                if not (x0-12 <= uv[0] <= x1+12 and y0-12 <= uv[1] <= y1+12):
                    inliers = False
            if inliers:
                pairs.append((a['score']+b['score']-distance*30, a, b, distance, dz))
    if not pairs:
        raise ValueError('Cross-view disagreement: no consistent tube rim pair; refusing descent')
    _, top, main, distance, dz = max(pairs, key=lambda p: p[0])
    p = np.array(top['point_world_m'])
    p[2] = (p[2] + main['point_world_m'][2])/2
    measurement.update(rim_point_world_m=p.tolist(), selected={'top': top, 'main': main},
                       cross_view_distance_m=distance, cross_view_height_difference_m=dz,
                       fusion='top_xy_mean_of_consistent_top_main_z')
    return measurement
