"""Audit actual episode artifacts before closing a task's full wall-clock timer."""
import argparse
import json
from pathlib import Path
from ablation.io import sha256,write_json
from generalization.timing import STUDY,finish_task
from recovery.run import verify_base


def audit(task):
    root=STUDY/task;rows=[];images=0;versions=0
    for p in sorted(root.glob('*/*/result.json')):
        r=json.loads(p.read_text());run=p.parent
        m=json.loads((run/'source_manifest.json').read_text())
        assert r['task']==task
        assert all(sha256(run/'source_snapshot'/k)==v for k,v in m['files'].items())
        for dpath in (run/'decisions').glob('*.json'):
            d=json.loads(dpath.read_text())
            for evidence in d['image_evidence'].values():
                assert sha256(evidence['path'])==evidence['sha256'];images+=1
            for evidence in d.get('auxiliary_image_evidence',{}).get('image_evidence',{}).values():
                assert sha256(evidence['path'])==evidence['sha256'];images+=1
        for version in (run/'interactive_source_versions').glob('obs_*.json'):
            record=json.loads(version.read_text())
            for name,digest in record['files'].items():
                assert sha256(run/'interactive_source_versions'/digest/name)==digest
                if r['split']=='test':assert digest==m['files'][name]
            versions+=1
        events=[json.loads(line) for line in (run/'trace.jsonl').read_text().splitlines()]
        assert sum(e['op']=='start_evaluation' for e in events)==1
        if r['split']=='test':
            assert r['actual_budget_sim_s']==r['original_budget_sim_s']
            assert r['elapsed_sim_s']<=r['actual_budget_sim_s']+1e-6
        original=json.loads((run/'private/evaluation.json').read_text())
        assert not r['success'] or (original['success'] and not r['action_error'])
        if r.get('visual_placement_verdict') is not None and r['success']:
            assert r['visual_placement_verdict']=='released_and_stable'
            close_times=[i for i,e in enumerate(events) if e['op']=='close_gripper']
            assert close_times and any(e['op']=='open_gripper' for e in events[close_times[-1]+1:])
            visual=json.loads((run/'visual_placement.json').read_text())
            assert all(sha256(v['path'])==v['sha256'] for v in visual['image_evidence'].values())
        row={k:r[k] for k in ['split','layout','attempt','success','reason','elapsed_sim_s']}
        if (run/'recovery_state.json').exists():
            state=json.loads((run/'recovery_state.json').read_text())
            row['grasp_attempts']=len(state['attempts'])
            row['automatic_recoveries']=sum(bool(e.get('automatic_recovery')) for e in state['events'])
            row['visually_held_after_retry']=any(v.get('verdict')=='held' for a in state['attempts'][1:] for v in a.get('verifications',[]))
        rows.append(row)
    write_json(root/'audit.json',{'verified_episode_source_snapshots':len(rows),
        'verified_image_references':images,'verified_interactive_source_versions':versions,
        'one_evaluation_start_per_episode':True,'unchanged_v2_base_files':verify_base(),'episodes':rows})
    if task=='grasp_erlenmeyer_flask_from_orbital_shaker':
        offsets=[]
        for row in rows:
            run=root/row['layout']/row['attempt']
            layout=json.loads((run/'private/layout.json').read_text())
            if row['split']=='test':offsets.append(tuple(layout['group_offsets']['flask_on_shaker_tray']))
            calibration=json.loads((run/'hardware_calibration.json').read_text())
            manifest=json.loads((run/'source_manifest.json').read_text())
            assert calibration['sha256']==manifest['files']['config/nero_tool.json']
        assert len(offsets)==3 and len(set(offsets))==3
        write_json(root/'hardware_and_layout_audit.json',{
            'original_robot':'nero_gripper_d435','independent_surface_constrained_verification_layouts':3,
            'actual_group_offsets_checked_in_private_logs':True,'tool_config_matches_each_episode_snapshot':True,
            'controller_extension':'bounded own-gravity compensation and orientation settling; original v2 files unchanged'})
    finish_task(task)
    dev=[r for r in rows if r['split']=='dev'];tests=[r for r in rows if r['split']=='test']
    text=[f'# {task}','',f'开发：{sum(r["success"] for r in dev)}/{len(dev)}；独立新位置验证：{sum(r["success"] for r in tests)}/{len(tests)}。',
        '开发结果与验证结果分开；未修改原评估器，验证使用原时限。完整墙钟阶段明细见上级 REPORT.md / summary.json。','',
        '|阶段|位置/回合|成功|抓取次数|自动恢复次数|动作秒数|原因|','|---|---|---|---:|---:|---:|---|']
    for r in rows:text.append(f'|{r["split"]}|{r["layout"]}/{r["attempt"]}|{r["success"]}|{r.get("grasp_attempts",0)}|{r.get("automatic_recoveries",0)}|{r["elapsed_sim_s"]:.3f}|{r["reason"]}|')
    (root/'REPORT.md').write_text('\n'.join(text)+'\n')
    print(json.dumps({'task':task,'dev':len(dev),'verification_successes':sum(r['success'] for r in tests),'tests':len(tests)}))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--task',required=True);a=p.parse_args();audit(a.task)
