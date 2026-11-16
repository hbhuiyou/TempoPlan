"""Task-independent RGB-D grounding of a pixel selected after image review."""
import numpy as np
from .io import load_depth
from .geometry import deproject


def _camera_depth(observation, view):
    camera = observation.get('cameras', {}).get(view)
    required = ('depth_m', 'K', 'position_world_m', 'quat_world_from_optical_wxyz')
    if not camera or any(camera.get(name) is None for name in required):
        raise ValueError(f"View {view!r} has no calibrated depth")
    depth = camera['depth_m']
    if not isinstance(depth, np.ndarray):
        depth = load_depth(depth)
    if depth.ndim != 2 or not depth.size:
        raise ValueError("Expected a nonempty two-dimensional depth image")
    return camera, depth


def point_from_pixel(observation, view, pixel, radius=2, quantile=.5, depth_pixel=None, max_spread_m=.03):
    if not isinstance(radius,int) or not 0<=radius<=8:raise ValueError('Invalid depth neighborhood')
    if not 0<=quantile<=1:raise ValueError('Invalid depth quantile')
    uv=np.asarray(pixel,float)
    if uv.shape!=(2,) or not np.isfinite(uv).all():raise ValueError('Invalid pixel')
    camera, depth = _camera_depth(observation, view)
    sample_uv=np.asarray(pixel if depth_pixel is None else depth_pixel,float)
    if sample_uv.shape!=(2,) or not np.isfinite(sample_uv).all():raise ValueError('Invalid depth pixel')
    if not np.isfinite(max_spread_m) or not 0<max_spread_m<=.1:raise ValueError('Invalid uncertainty bound')
    x,y=np.rint(sample_uv).astype(int);h,w=depth.shape
    if not (0<=uv[0]<w and 0<=uv[1]<h):raise ValueError('Target pixel outside image')
    if not (0<=x<w and 0<=y<h):raise ValueError('Pixel outside image')
    patch=depth[max(0,y-radius):min(h,y+radius+1),max(0,x-radius):min(w,x+radius+1)]
    valid=patch[np.isfinite(patch)&(patch>0)&(patch<10)]
    if not valid.size:raise ValueError('No valid depth; inspect another view')
    spread=float(valid.max()-valid.min())
    if spread>max_spread_m:
        raise ValueError(f'Depth neighborhood spans {spread:.4f}m; select an unoccluded surface pixel')
    z=float(np.quantile(valid,quantile))
    xyz=deproject(uv,z,camera['K'],camera['position_world_m'],camera['quat_world_from_optical_wxyz'])
    return {'point_world_m':xyz.tolist(),'measurement_id':observation['measurement_id'],
            'view':view,'pixel_xy':uv.tolist(),'depth_pixel_xy':sample_uv.tolist(),
            'depth_m':z,'depth_quantile':quantile,
            'valid_depth_samples':int(valid.size),'depth_spread_m':spread}


def point_from_region(observation,view,pixel,box,band_m=.008):
    """Ground a chosen object center using a coherent front depth surface.

    A tight RGB region is supplied by the planner. This handles hollow rims
    without assuming the center ray hits the front surface. It is not semantic
    segmentation and cannot separate two overlapping objects inside one box.
    """
    uv=np.asarray(pixel,float);bounds=np.asarray(box,float)
    if uv.shape!=(2,) or bounds.shape!=(4,) or not np.isfinite(uv).all() or not np.isfinite(bounds).all():
        raise ValueError('Invalid region')
    camera, depth = _camera_depth(observation, view)
    h, w = depth.shape
    x0,y0,x1,y1=map(int,bounds)
    if not (0<=x0<uv[0]<x1<=w and 0<=y0<uv[1]<y1<=h):raise ValueError('Target must lie in image region')
    if not .001<=band_m<=.02:raise ValueError('Invalid front surface band')
    patch=depth[y0:y1,x0:x1];valid=patch[np.isfinite(patch)&(patch>0)&(patch<10)]
    if valid.size<6:raise ValueError('Too little valid region depth')
    front=float(np.quantile(valid,.01));surface=valid[(valid>=front-.002)&(valid<=front+band_m)]
    if surface.size<6:raise ValueError('Front surface has insufficient support')
    z=float(np.median(surface))
    xyz=deproject(uv,z,camera['K'],camera['position_world_m'],camera['quat_world_from_optical_wxyz'])
    return {'point_world_m':xyz.tolist(),'measurement_id':observation['measurement_id'],'view':view,
            'pixel_xy':uv.tolist(),'box_xyxy':bounds.tolist(),'sampling':'front_surface_band',
            'depth_m':z,'valid_depth_samples':int(surface.size),'total_depth_samples':int(valid.size),
            'depth_spread_m':float(surface.max()-surface.min()),'front_band_m':band_m}
