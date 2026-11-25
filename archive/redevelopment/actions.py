"""Review image first; ground pixels and issue canonical TCP actions."""
import json
from pathlib import Path
import shutil
import time
from cap.client import RobotAPI
from cap.equipment import ROOT
from ablation.io import write_json,sha256
from cross_robot.control import observe
from modular.perception import point_from_pixel,point_from_region


def gap_on_support_plane(run,label,pixel,support_label):
    """Infer an opening centre on a nearby measured horizontal support plane.

    A hole's background depth is not the support height. Preserve the measured
    support point and camera ray as explicit geometric inference evidence.
    """
    import numpy as np
    from cap.geometry import rotation
    run=Path(run);s=json.loads((run/'controller_state.json').read_text())
    path=run/'landmarks.json';data=json.loads(path.read_text());support=data[support_label]
    if support['measurement_id']!=s['measurement_id']:raise ValueError('Measure support in current view first')
    c=s['observation']['cameras']['top'];origin=np.asarray(c['position_world_m'])
    ray=rotation(c['quat_world_from_optical_wxyz'])@np.linalg.solve(np.asarray(c['K']),[*pixel,1.])
    distance=(support['point_world_m'][2]-origin[2])/ray[2]
    if distance<=0:raise ValueError('Invalid support plane intersection')
    result={'point_world_m':(origin+distance*ray).tolist(),'pixel_xy':pixel,
            'measurement_id':s['measurement_id'],'view':'top','inferred':True,
            'method':'opening pixel ray intersected with local horizontal support height',
            'support_landmark':support_label,'support_evidence':support}
    data[label]=result;write_json(path,data);return result


def ground(run,label,view,pixel,box=None,**kwargs):
    run=Path(run);s=json.loads((run/'controller_state.json').read_text());o=s['observation']
    point=point_from_region(o,view,pixel,box,**kwargs) if box else point_from_pixel(o,view,pixel,**kwargs)
    path=run/'landmarks.json';data=json.loads(path.read_text()) if path.exists() else {}
    data[label]=point;write_json(path,data);return point


def perform(run,reason,commands):
    run=Path(run);s=json.loads((run/'controller_state.json').read_text());mid=s['measurement_id']
    if not reason.strip() or not mid:raise ValueError('Current image review and explicit reason required')
    api=RobotAPI(run);record={'measurement_id':mid,'reason':reason,'epoch':time.time(),
        'image_evidence':{v:{'path':c['rgb'],'sha256':sha256(c['rgb'])} for v,c in s['observation']['cameras'].items()},
        'commands':commands,'executed':[],'source_versions':{}}
    auxiliary=run/'auxiliary_views'/f'{mid}.json'
    if auxiliary.exists():record['auxiliary_image_evidence']=json.loads(auxiliary.read_text())
    for p in (ROOT/'redevelopment').glob('*.py'):
        digest=sha256(p);record['source_versions'][str(p.relative_to(ROOT))]=digest
        dest=run/'interactive_source_versions'/digest/p.name;dest.parent.mkdir(parents=True,exist_ok=True)
        if not dest.exists():shutil.copy2(p,dest)
    try:
        for c in commands:
            op=c['op'];args={k:v for k,v in c.items() if k!='op'}
            if op=='verify_grasp_pose':
                import numpy as np
                from scipy.spatial.transform import Rotation
                from cross_robot.geometry import rotation
                current=api.call('state')
                maximum=float(args.get('maximum_position_error_m',.003))
                angular=float(args.get('maximum_orientation_error_rad',.03))
                if not 0<maximum<=.015 or not 0<angular<=.08:raise ValueError('Grasp check cannot relax native endpoint limits')
                dp=float(np.linalg.norm(np.asarray(current['tcp_position_world_m'])-args['position_world_m']))
                da=float(np.linalg.norm(Rotation.from_matrix(rotation(current['tcp_quaternion_wxyz'])@
                    rotation(args['quaternion_wxyz']).T).as_rotvec()))
                check={'position_error_m':dp,'orientation_error_rad':da,
                    'maximum_position_error_m':maximum,'maximum_orientation_error_rad':angular,
                    'seated':dp<=maximum and da<=angular,'robot':current}
                record['executed'].append({'op':op,'result':check})
                if not check['seated']:raise RuntimeError('Grasp pose not seated; closing skipped; reobserve and replan')
                continue
            r=api.call(op,measurement_id=mid,**args);record['executed'].append({'op':op,'result':r})
            if op in {'move_tcp_pose','open_gripper','close_gripper','set_gripper_fraction'}:
                evidence=api.call('observe',views=['top','main'],geometry=True)
                record['executed'][-1]['after_observation']=evidence['measurement_id']
    except Exception as exc:
        record['error']=str(exc)
    path=run/'decisions';path.mkdir(exist_ok=True)
    write_json(path/f'decision_{len(list(path.glob("decision_*.json"))):04}.json',record)
    result=observe(run);result['execution_error']=record.get('error');return result


def wrist_observe(run,reason):
    run=Path(run);s=json.loads((run/'controller_state.json').read_text());api=RobotAPI(run)
    api.call('enable_wrist',measurement_id=s['measurement_id'],visual_reason=reason)
    o=api.call('observe',views=['wrist'],geometry=False)
    if o['robot']['elapsed_sim_s']!=s['observation']['robot']['elapsed_sim_s']:
        raise ValueError('Obtain fresh fixed views after robot advances')
    path=o['cameras']['wrist']['rgb'];record={'reason':reason,'fixed_measurement_id':s['measurement_id'],
        'wrist_measurement_id':o['measurement_id'],'path':path,'sha256':sha256(path)}
    write_json(run/'auxiliary_views'/f"{s['measurement_id']}.json",record);return path


def assess_grasp(run,verdict,reason):
    run=Path(run);s=json.loads((run/'controller_state.json').read_text())
    if verdict not in {'held','empty','lost','uncertain'}:raise ValueError('Explicit grasp verdict required')
    s['attempts'].append({'measurement_id':s['measurement_id'],'verdict':verdict,'reason':reason})
    s['phase']='holding' if verdict=='held' else 'needs_relocalization';write_json(run/'controller_state.json',s)


def assess_held(run,reason):
    return assess_grasp(run,'held',reason)


def assess_release(run,reason,confirmed=False):
    """Track deliberate placement separately from an accidental lost grasp."""
    run=Path(run);s=json.loads((run/'controller_state.json').read_text())
    if not reason.strip():raise ValueError('Image-based release reason required')
    s.setdefault('release_events',[]).append({'measurement_id':s['measurement_id'],
        'confirmed_free_of_tool':bool(confirmed),'reason':reason})
    s['phase']='released' if confirmed else 'release_pending';write_json(run/'controller_state.json',s)


def finish(run,verdict,reason):
    run=Path(run);s=json.loads((run/'controller_state.json').read_text())
    if verdict not in {'released_and_stable','lid_removed_and_held','not_complete','uncertain'} or not reason.strip():
        raise ValueError('Explicit final image assessment required')
    write_json(run/'visual_completion.json',{'verdict':verdict,'reason':reason,'epoch':time.time(),
        'measurement_id':s['measurement_id'],'image_evidence':{v:{'path':c['rgb'],'sha256':sha256(c['rgb'])}
          for v,c in s['observation']['cameras'].items()}})
    return RobotAPI(run).finish()
