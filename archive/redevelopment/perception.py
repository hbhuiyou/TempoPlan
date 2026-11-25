"""Current RGB-D shape estimates inside an explicitly reviewed image region."""
import numpy as np
from PIL import Image
from scipy.optimize import least_squares
from ablation.io import load_depth,sha256
from cap.geometry import rotation


def fit_vertical_cylinder(observation,view,box,z_band,initial_xy,
                          radius_bounds=(.008,.035),dark_threshold=100):
    """Estimate a near-vertical stem axis from a visible curved surface.

    Region selection and the world-height band are planner inputs. This is
    not an object detector, and flared/tilted stems require another model.
    """
    if view not in {'top','main'}:raise ValueError('Calibrated RGB-D view required')
    camera=observation['cameras'][view];rgb=np.asarray(Image.open(camera['rgb']))
    depth=load_depth(camera['depth_m']);x0,y0,x1,y1=map(int,box)
    if not 0<=x0<x1<=depth.shape[1] or not 0<=y0<y1<=depth.shape[0]:raise ValueError('Image region bounds')
    if not z_band[0]<z_band[1] or not 0<radius_bounds[0]<radius_bounds[1]:raise ValueError('Shape bounds')
    yy,xx=np.mgrid[y0:y1,x0:x1];uv=np.c_[xx.ravel(),yy.ravel(),np.ones(xx.size)]
    z=depth[yy,xx].ravel()
    xyz=(uv@np.linalg.inv(camera['K']).T*z[:,None])@rotation(camera['quat_world_from_optical_wxyz']).T
    xyz+=np.asarray(camera['position_world_m'])
    color=rgb[yy,xx].reshape(-1,3)
    keep=np.isfinite(xyz).all(1)&(z>0)&(color.max(1)<dark_threshold)&(xyz[:,2]>z_band[0])&(xyz[:,2]<z_band[1])
    points=xyz[keep]
    if len(points)<20:raise ValueError('Insufficient visible stem points')
    initial=np.asarray(initial_xy,float)
    fit=least_squares(lambda p:np.linalg.norm(points[:,:2]-p[:2],axis=1)-p[2],
        [*initial,sum(radius_bounds)/2],bounds=([*(initial-.05),radius_bounds[0]],
        [*(initial+.05),radius_bounds[1]]),loss='soft_l1',f_scale=.001)
    center=fit.x[:2];radius=float(fit.x[2])
    residual=np.linalg.norm(points[:,:2]-center,axis=1)-radius
    angles=np.sort(np.mod(np.arctan2(points[:,1]-center[1],points[:,0]-center[0]),2*np.pi))
    span=float(2*np.pi-np.diff(np.r_[angles,angles[0]+2*np.pi]).max())
    rms=float(np.sqrt(np.mean(residual**2)))
    if span<1. or rms>.002 or min(radius-radius_bounds[0],radius_bounds[1]-radius)<.0001:
        raise ValueError('Cylinder fit is ambiguous or does not match the visible surface')
    return {'measurement_id':observation['measurement_id'],'view':view,'box_xyxy':list(box),
        'z_band_m':list(z_band),'axis_xy_m':center.tolist(),'radius_m':radius,
        'point_count':len(points),'rms_radial_error_m':rms,'visible_angle_span_rad':span,
        'points_world_m':points.tolist(),'source_rgb_sha256':sha256(camera['rgb']),
        'method':'Reviewed ROI, RGB/height filtering, robust vertical cylinder fit',
        'target_object_truth_used':False,'assumption':'Near-vertical cylindrical stem inside selected height band'}
