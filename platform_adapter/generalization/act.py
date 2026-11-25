"""Thin interactive entry: actual image judgments must be supplied by the model."""
import json
from pathlib import Path
import shutil
import time
from platform_adapter.recovery.control import execute
from platform_adapter.modular.control import decide
from platform_adapter.ablation.io import sha256,write_json
from platform_adapter.cap.equipment import ROOT


def act(run,phase,reason,steps=None,**kwargs):
    run=Path(run);s=json.loads((run/'planner_state.json').read_text())
    versions={}
    for rel in ['platform_adapter/modular/programs.py','platform_adapter/generalization/programs.py','platform_adapter/generalization/act.py','platform_adapter/generalization/alignment.py','platform_adapter/generalization/pipette_transfer.py','platform_adapter/generalization/observe.py']:
        digest=sha256(ROOT/rel);target=run/'interactive_source_versions'/digest/rel
        target.parent.mkdir(parents=True,exist_ok=True)
        if not target.exists():shutil.copy2(ROOT/rel,target)
        versions[rel]=digest
    write_json(run/'interactive_source_versions'/f"{s['measurement_id']}.json",{
        'measurement_id':s['measurement_id'],'wall_ns':time.time_ns(),'files':versions})
    d=dict(phase=phase,measurement_id=s['measurement_id'],inspected_views=s['views'],visual_reason=reason,**kwargs)
    auxiliary=run/'auxiliary_views'/f"{s['measurement_id']}.json"
    if auxiliary.exists():
        d['auxiliary_image_evidence']=json.loads(auxiliary.read_text())
    placement=d.pop('placement_verdict',None)
    if placement is not None:
        if phase!='finish' or placement not in {'released_and_stable','not_complete','uncertain'}:
            raise ValueError('Explicit final placement verdict required')
        write_json(run/'visual_placement.json',{'measurement_id':s['measurement_id'],'verdict':placement,
            'visual_reason':reason,'image_evidence':{k:{'path':v['rgb'],'sha256':sha256(v['rgb'])}
                for k,v in s['observation']['cameras'].items()}})
    if steps is not None:d['steps']=steps
    p=decide(run,d) if phase=='skills' else execute(run,d)
    print(json.dumps({k:p.get(k) for k in ['panel','robot','execution_error','perception_rejection']},ensure_ascii=False))
    return p
