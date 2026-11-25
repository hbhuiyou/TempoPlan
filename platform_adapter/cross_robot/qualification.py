"""Measured, configuration-bound onboarding for previously unseen robot IDs.

Run against a live calibration episode. Qualification is local motion evidence,
not a global workspace/collision certificate or a guarantee of grasp success.
"""
import argparse
import hashlib
import json
from pathlib import Path
from platform_adapter.cap.equipment import ROOT,PIPETTE
from platform_adapter.ablation.io import write_json,sha256


def runtime_sources():
    return {p.relative_to(ROOT).as_posix(): sha256(p) for p in sorted(Path(__file__).parent.glob('*.py'))}


def fingerprint(hardware):
    spec=hardware['robot_spec'];asset=spec.get('usd_path')
    path=PIPETTE/asset if asset else None
    data={key:hardware[key] for key in ['robot_spec','ee_to_tcp','control_profile','arm_joint_names',
        'gripper_joint_names','gripper_joint_units','gripper_drive','sim_dt','motion_policy','motion_contract']}
    data['base_pose']={key:[round(v,6) for v in hardware[key]] for key in ['base_position_m','base_quaternion_wxyz']}
    data['asset_usd_sha256']=sha256(path) if path and path.is_file() else None
    data['runtime_sources']=hardware['runtime_sources']
    digest=hashlib.sha256(json.dumps(data,sort_keys=True,allow_nan=False).encode()).hexdigest()
    return digest,data


def validate_contract(hardware):
    n=hardware['kinematics']['arm_dof']
    if n<6:raise ValueError('This full-pose controller requires at least6 arm DOF; lower-DOF task masks are not implemented')
    if len(hardware['arm_joint_names'])!=n or hardware['kinematics']['jacobian_shape']!=[6,n]:
        raise ValueError('Runtime joint count/Jacobian contract mismatch')
    if not hardware['gripper_joint_units'] or not set(hardware['gripper_joint_units'])<={'m','rad'}:
        raise ValueError('Unsupported gripper actuator units or missing gripper adapter')
    if hardware['motion_policy']!='continuous':raise ValueError('Qualification applies to continuous policy only')


def validate_certificate(path,hardware,require_grasp=True):
    path=Path(path).resolve()
    if not path.is_relative_to(ROOT):raise ValueError('Qualification must stay inside project')
    record=json.loads(path.read_text());validate_contract(hardware)
    digest,_=fingerprint(hardware)
    if record.get('fingerprint')!=digest:raise ValueError('Qualification fingerprint changed: asset, model, installation, tool, drive, policy, dt or source changed')
    if not record.get('motion_passed') or (require_grasp and not record.get('gripper_passed')):
        raise ValueError('Motion or grasp-adapter qualification did not pass')
    for rel,expected in record.get('evidence_files',{}).items():
        p=(ROOT/rel).resolve()
        if not p.is_relative_to(ROOT) or not p.is_file() or sha256(p)!=expected:
            raise ValueError('Qualification evidence missing or changed: '+rel)
    if not record.get('evidence_files'):raise ValueError('Measured qualification evidence required')
    return record


def qualify(run,mode='grasp'):
    from platform_adapter.cap.client import RobotAPI
    from platform_adapter.cross_robot.probe import probe
    from platform_adapter.cross_robot.geometry import rotation,quaternion
    from scipy.spatial.transform import Rotation
    import numpy as np
    run=Path(run).resolve();api=RobotAPI(run)
    manifest=json.loads((run/'source_manifest.json').read_text())
    if manifest['episode_kind'] not in {'calibration','hardware'}:raise ValueError('Qualification requires a separate calibration episode')
    hardware=json.loads((run/'hardware.json').read_text());validate_contract(hardware)
    if runtime_sources()!=hardware['runtime_sources']:
        raise ValueError('Source changed after calibration launch; start a fresh calibration episode')
    own=api.call('joint_consistency_probe')
    own_pass=own['serial_model_max_position_error_m']<=.001 and own['serial_model_max_orientation_error_rad']<=.01
    if not own_pass:raise RuntimeError('Own-joint/model validation failed; recalibrate before motion profiling')
    if mode=='grasp':
        motion=probe(run);motion_pass=motion['passed'];gripper_pass=motion['passed']
        evidence=['source_manifest.json','hardware.json','joint_consistency_probe.json','empty_motion_probe.json']
    elif mode=='motion_only':
        o=api.call('observe',views=['top','main'],geometry=True);mid=o['measurement_id']
        api.call('open_gripper',measurement_id=mid)
        s=api.call('state');p=np.asarray(s['tcp_position_world_m']);q=s['tcp_quaternion_wxyz']
        turned=quaternion(Rotation.from_rotvec([0,0,.05]).as_matrix()@rotation(q));rows=[]
        for name,position,orient in [('up',p+[0,0,.01],q),('return',p,q),('turn',p,turned),('restore',p,q)]:
            r=api.call('move_tcp_pose',measurement_id=mid,position_world_m=position.tolist(),
                quaternion_wxyz=orient,speed_m_s=.05,angular_speed_rad_s=.3,motion_context='empty')
            rows.append({'name':name,'result':r})
        motion={'responses':rows,'passed':all(r['result']['maximum_tcp_tracking_error_m']<=.015 and
            r['result']['endpoint_error_m']<=.015 and r['result']['orientation_error_rad']<=.08 for r in rows)}
        write_json(run/'motion_only_probe.json',motion);motion_pass=motion['passed'];gripper_pass=False
        evidence=['source_manifest.json','hardware.json','joint_consistency_probe.json','motion_only_probe.json']
    else:raise ValueError('Unknown qualification mode')
    digest,identity=fingerprint(hardware)
    record={'fingerprint':digest,'identity':identity,'mode':mode,'motion_passed':bool(own_pass and motion_pass),
        'gripper_passed':bool(gripper_pass),'evidence_files':{str((run/name).relative_to(ROOT)):sha256(run/name) for name in evidence},
        'scope':'Measured own motion near probe posture. Grasp mode additionally checks empty gripper. No held-object dynamics or global collision clearance certified.',
        'loaded_response_qualified':False}
    write_json(run/'qualification.json',record)
    return {'qualification':str(run/'qualification.json'),'motion_passed':record['motion_passed'],
            'gripper_passed':record['gripper_passed'],'fingerprint':digest}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',required=True)
    p.add_argument('--mode',choices=['grasp','motion_only'],default='grasp');a=p.parse_args()
    print(json.dumps(qualify(a.run,a.mode),ensure_ascii=False))


if __name__=='__main__':main()
