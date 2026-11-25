"""Derive a provisional tool frame from robot-only open-finger geometry."""
import argparse
import json
from pathlib import Path
import numpy as np
from platform_adapter.cross_robot.geometry import quaternion
from platform_adapter.ablation.io import write_json, sha256
from platform_adapter.cap.equipment import ROOT


def closing_axis(open_parts, closed_parts, approach_axis):
    z=np.asarray(approach_axis,float);z=z/np.linalg.norm(z)
    a,b=open_parts
    if closed_parts is not None:
        ca,cb=closed_parts
        # Difference of measured mesh motions cancels common axial motion and
        # static asymmetric pad offsets. Link origins need not be on the jaws.
        closing=(np.asarray(a['ee_local_tip_median_m'])-ca['ee_local_tip_median_m'])-(
            np.asarray(b['ee_local_tip_median_m'])-cb['ee_local_tip_median_m'])
    else:
        closing=np.asarray(a['ee_local_body_origin_m'])-b['ee_local_body_origin_m']
    closing=closing-z*(closing@z)
    if np.linalg.norm(closing)<.005:
        raise ValueError('Insufficient measured opening to identify closing axis; acquire both open and empty-closed geometry')
    return closing/np.linalg.norm(closing)


def derive(probe_path):
    probe_path = Path(probe_path); g = json.loads(probe_path.read_text())
    if abs(g['stage_meters_per_unit']-1) > 1e-9 or len(g['parts']) != 2:
        raise ValueError('Two measured own fingers in a metre stage required')
    if not g['state']['gripper']['is_open']:
        raise ValueError('Open gripper geometry required to identify closing axis')
    z=np.asarray(g.get('approach_axis_ee',[0,0,1]),float);z=z/np.linalg.norm(z)
    reference_path=probe_path.with_name('hardware_geometry_closed.json')
    reference=json.loads(reference_path.read_text()) if reference_path.exists() else g
    if reference_path.exists() and not reference['state']['gripper']['is_closed_empty_reference']:
        raise ValueError('Closed geometry reference did not reach its measured setpoint tolerance')
    x=closing_axis(g['parts'],reference['parts'] if reference_path.exists() else None,z)
    y=np.cross(z,x)
    ra,rb=reference['parts']
    xyz = (np.asarray(ra['ee_local_tip_median_m'])+rb['ee_local_tip_median_m'])/2
    front=min(part.get('tip_projection_max_m',part['ee_local_max_m'][2]) for part in [ra,rb])
    xyz += z*(front-.009-xyz@z)
    xyz[np.abs(xyz)<.001]=0
    c = {'robot': g['robot'], 'reference_link': g['reference_link'],
         'ee_to_tcp': {'position_m': xyz.tolist(), 'quaternion_wxyz': quaternion(np.column_stack([x,y,z]))},
         'axes': {'approach': '+z', 'closing': '+x'}, 'units': 'm,rad,wxyz',
         'source': str(probe_path.resolve()), 'source_sha256': sha256(probe_path),
         'contact_reference_source':str(reference_path.resolve()) if reference_path.exists() else str(probe_path.resolve()),
         'contact_reference_sha256':sha256(reference_path) if reference_path.exists() else sha256(probe_path),
         'method': 'Closing axis from measured difference of open/closed mesh-front motions, projected perpendicular to calibrated approach; link-origin separation is a provisional fallback if no closed sample exists. Fixed nominal TCP 9mm behind the closed reference finger fronts; contact center may vary with opening.',
         'status': 'Geometry-derived provisional calibration; actual empty-motion and grasp evidence required',
         'aperture_m_calibrated': False, 'task_target_coordinates_used': False}
    out = ROOT/'platform_adapter/config/cross_robot_tools'/f"{g['robot']}.json"
    if out.exists(): raise FileExistsError('Version an existing calibration instead of overwriting it')
    write_json(out,c)
    return out,c


if __name__ == '__main__':
    p=argparse.ArgumentParser();p.add_argument('--probe',required=True);a=p.parse_args()
    out,c=derive(a.probe);print(json.dumps({'file':str(out),'calibration':c}))
