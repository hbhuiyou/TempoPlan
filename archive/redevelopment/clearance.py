"""Bound complete tool and held round plate against an observed shelf gap.

The robot contributes its own meshes/calibration. Shelf limits and the held
surface point are measured RGB-D inputs; no scene object pose API is used.
"""
import itertools
import numpy as np
from cross_robot.geometry import ee_from_tcp,rotation


def cylinder_pad_inset(geometry,tool,radius,clearance=.005):
    """Cover a cylinder cross section with both pads while keeping palm out.

    Bounding meshes establish a longitudinal envelope, not contact or swept
    collision proof. Radius must come from task perception/shape estimation.
    """
    if not 0<radius<.1 or not 0<clearance<.03:raise ValueError('Cylinder dimensions required')
    axis=rotation(tool['quaternion_wxyz'])[:,2];origin=np.asarray(tool['position_m'])
    palm=[];fingers=[]
    for part in geometry['parts']:
        corners=np.array(list(itertools.product(*zip(part['ee_local_min_m'],part['ee_local_max_m']))))
        along=(corners-origin)@axis
        bounds=[float(along.min()),float(along.max())]
        (palm if part['body']==geometry['reference_link'] else fingers).append(bounds)
    if len(palm)!=1 or len(fingers)<2:raise ValueError('Palm and at least two fingers required')
    back=max(b[0] for b in fingers);front=min(b[1] for b in fingers)
    lower=radius-front;upper=min(-radius-back,-radius-palm[0][1]-clearance)
    if lower>upper:raise ValueError('No full cylinder coverage with required palm clearance')
    return {'insertion_beyond_axis_m':upper,'allowed_insertion_interval_m':[lower,upper],
        'finger_pad_longitudinal_bounds_from_tcp_m':[back,front],
        'palm_front_from_tcp_m':palm[0][1],'estimated_radius_m':radius,
        'palm_clearance_m':clearance,'scope':'Own geometry envelope only; verify actual pose and contact'}


def shelf_clearance(geometry,tool,source_robot,surface_point,radius,thickness,
                    floor_z,ceiling_z,candidates,margin=.010,entry_plane_x=None,tcp_x=None):
    if not 0<radius<.3 or not 0<thickness<.1 or ceiling_z<=floor_z:
        raise ValueError('Measured plate and gap dimensions required')
    source_r=rotation(source_robot['tcp_quaternion_wxyz'])
    tcp=np.asarray(source_robot['tcp_position_world_m'])
    # The observed central top-surface point is half a thickness above centre.
    local=source_r.T@(np.asarray(surface_point)-tcp-[0,0,thickness/2])
    rows=[]
    for name,q in candidates:
        r=rotation(q);ee_p,ee_q=ee_from_tcp([0,0,0],q,tool);ee_r=rotation(ee_q)
        points=[];outside=[]
        for part in geometry['parts']:
            corners=np.array(list(itertools.product(*zip(part['ee_local_min_m'],part['ee_local_max_m']))))
            occupied=corners@ee_r.T+ee_p
            if entry_plane_x is not None and tcp_x is not None and occupied[:,0].max()+tcp_x<entry_plane_x-margin:
                outside.append({'body':part['body'],'maximum_world_x_m':float(occupied[:,0].max()+tcp_x)})
                continue
            points.append(occupied)
        if not points:raise ValueError('At least one entering tool part required')
        points=np.concatenate(points)
        normal=r@source_r.T@np.array([0,0,1.])
        half=radius*np.sqrt(max(0.,1-normal[2]**2))+thickness/2*abs(normal[2])
        offset=r@local
        lower=min(float(points[:,2].min()),float(offset[2]-half))
        upper=max(float(points[:,2].max()),float(offset[2]+half))
        interval=[float(floor_z+margin-lower),float(ceiling_z-margin-upper)]
        rows.append({'name':name,'quaternion_wxyz':q,'relative_z_bounds_m':[lower,upper],
            'allowed_tcp_z_interval_m':interval,'fits':interval[0]<=interval[1],
            'tcp_z_m':sum(interval)/2,'object_center_offset_world_m':offset.tolist(),
            'plate_half_vertical_extent_m':float(half),
            'tool_parts_outside_front_plane':outside,
            'extra_vertical_slack_m':interval[1]-interval[0]})
    feasible=[row for row in rows if row['fits']]
    if not feasible:raise ValueError('No tool/object orientation fits the measured gap with margin')
    chosen=max(feasible,key=lambda row:row['extra_vertical_slack_m'])
    return {'chosen':chosen,'candidates':rows,'margin_each_side_m':margin,
        'scope':'Conservative open-tool bounding boxes plus held circular-plate estimate; not full arm or swept-volume collision certification',
        'plate_center_tool_local_m':local.tolist()}
