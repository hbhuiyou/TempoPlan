"""On-demand wrist RGB without discarding the fixed-camera depth measurement."""
import json
from pathlib import Path
from platform_adapter.ablation.io import sha256,write_json
from platform_adapter.cap.client import RobotAPI


def wrist(run,reason):
    run=Path(run);s=json.loads((run/'planner_state.json').read_text())
    if not str(reason).strip():raise ValueError('Explain the observed occlusion')
    api=RobotAPI(run)
    api.call('enable_wrist',measurement_id=s['measurement_id'],visual_reason=reason)
    obs=api.call('observe',views=['wrist'],geometry=False)
    if obs['robot']['elapsed_sim_s']!=s['observation']['robot']['elapsed_sim_s']:
        raise ValueError('Robot advanced; obtain a fresh fixed-camera observation')
    rgb=obs['cameras']['wrist']['rgb']
    write_json(run/'auxiliary_views'/f"{s['measurement_id']}.json",{
        'planner_measurement_id':s['measurement_id'],'sensor_measurement_id':obs['measurement_id'],
        'reason':reason,'elapsed_sim_s':obs['robot']['elapsed_sim_s'],
        'image_evidence':{'wrist':{'path':rgb,'sha256':sha256(rgb)}}})
    return rgb
