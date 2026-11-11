"""Post-hoc provenance checks for live model-reviewed development episodes."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import numpy as np
from ablation.io import sha256, write_json
from ablation.run import inside, verify
from cap.equipment import ROOT, inventory
from cap.experiment import verify_release


def audit_episode(run):
    run=inside(run)
    result=json.loads((run/'result.json').read_text())
    manifest=json.loads((run/'source_manifest.json').read_text())
    for name,digest in manifest['files'].items():
        assert sha256(run/'source_snapshot'/name)==digest, name
    trace=[json.loads(s) for s in (run/'trace.jsonl').read_text().splitlines()]
    observations={}
    enabled=False
    handoff=None
    for event in trace:
        if event['op']=='enable_wrist' and 'result' in event:
            assert not enabled
            assert event['args']['measurement_id'] in observations
            assert 'wrist' not in observations[event['args']['measurement_id']]['cameras']
            enabled=True
            handoff=observations[event['args']['measurement_id']]['robot']['elapsed_sim_s']
        if event['op']=='observe' and 'result' in event:
            observation=event['result']
            mid=observation['measurement_id']
            assert json.loads((run/'observations'/mid/'observation.json').read_text())==observation
            assert ('wrist' not in observation['cameras']) or enabled
            assert observation['phase']==('fine' if enabled else 'fixed')
            for name,camera in observation['cameras'].items():
                assert Path(camera['rgb']).is_relative_to(run) and Path(camera['rgb']).exists()
                if name=='wrist' or enabled:
                    assert set(camera)=={'rgb'}, (name,camera.keys())
            observations[mid]=observation
        elif event['op'] not in ['observe','start_evaluation','finish']:
            assert event['args']['measurement_id'] in observations
    decisions=[json.loads(p.read_text()) for p in sorted((run/'model_decisions').glob('decision_*.json'))]
    consumed=set()
    for decision in decisions:
        mid=decision['measurement_id']
        assert mid in observations and mid not in consumed
        consumed.add(mid)
        assert decision['visual_reason'].strip()
        assert decision.get('execution_result') is not None or decision.get('execution_error')
        for name,evidence in decision['image_evidence'].items():
            assert evidence['path']==observations[mid]['cameras'][name]['rgb']
            assert sha256(evidence['path'])==evidence['sha256']
        assert set(decision['inspected_views'])==set(decision['image_evidence'])
        if decision['action']=='enable_wrist':
            assert 'wrist' not in decision['inspected_views']
            assert any(e['op']=='enable_wrist' and e['args']['measurement_id']==mid for e in trace)
        if decision['action']=='move':
            v=np.array(decision['xyz_m'])
            assert np.linalg.norm(v)<=.02+1e-9 and np.linalg.norm(v[:2])<=.006+1e-9
            assert any(e['op']=='move_relative' and e['args']['measurement_id']==mid and
                       np.allclose(e['args']['xyz_m'],v) for e in trace)
            if observations[mid]['phase']=='fine':
                assert 'wrist' in decision['inspected_views']
    assert sum(e['op']=='close_gripper' for e in trace)<=1
    assert result['task_retries']==0 and result['elapsed_sim_s']<=7+1e-6
    if result['success']:
        assert not result['action_error'] and not any('error' in e for e in trace)
        metrics=result['metrics']
        assert metrics['height_delta']>.02 and metrics['above_hold_s']>=.5 and metrics['max_tilt_deg']<=35
    archive=json.loads((run/'depth_archive.json').read_text())
    for entry in archive.values():
        digest=hashlib.sha256()
        with gzip.open(run/entry['archive'],'rb') as source:
            for block in iter(lambda:source.read(1024*1024),b''): digest.update(block)
        assert digest.hexdigest()==entry['sha256_raw']
        assert 'wrist' not in entry['archive']
    errors=[e['error'] for e in trace if 'error' in e]
    timeline=['# 模型图像反馈时间线','',
              '每行对应当前模型在实际查看所列图像后提交的一次决定。完整输入、图像 SHA-256 与执行结果保存在 model_decisions/。', '',
              '| 观测 | 阶段 | 图像 | 动作 | 图像判断依据 |', '|---|---|---|---|---|']
    for decision in decisions:
        mid=decision['measurement_id']
        images=' / '.join(f"[{name}]({Path(e['path']).relative_to(run)})" for name,e in decision['image_evidence'].items())
        action=decision['action']
        if action=='move': action+=' '+str(decision['xyz_m'])+' m'
        reason=decision['visual_reason'].replace('|','\\|').replace('\n',' ')
        timeline.append(f"| {mid} | {observations[mid]['phase']} | {images} | {action} | {reason} |")
    (run/'VISUAL_TIMELINE.md').write_text('\n'.join(timeline)+'\n')
    return {'run':str(run.relative_to(ROOT)), 'layout':result['layout'], 'success':result['success'],
            'source_version_sha256':hashlib.sha256(json.dumps(manifest['files'],sort_keys=True).encode()).hexdigest(),
            'source_version_bridge_sha256':manifest['files']['staged/bridge.py'],
            'simulation_seconds':result['elapsed_sim_s'],'wall_seconds':result['wall_seconds'],
            'handoff_simulation_seconds':handoff,'model_decisions':len(decisions),
            'image_observations':len(observations),'wrist_frames':sum('wrist'in o['cameras'] for o in observations.values()),
            'lateral_image_reviewed_moves':int(sum(d['action']=='move' and np.linalg.norm(d['xyz_m'][:2])>0 for d in decisions)),
            'errors':errors, 'wrist_camera_fields':['rgb'], 'phase_order_verified':True,
            'source_snapshot_verified':True,'model_image_provenance_verified':True,
            'raw_depth_archives_verified':len(archive)}


def report(runs, output):
    output=inside(output)
    rows=[audit_episode(run) for run in runs]
    verify('mv_study_v1')
    for release in ['baseline_final','improved_v5']: verify_release(release)
    assert inventory()==json.loads((ROOT/'results/multiview_pipette_before.json').read_text())
    versions={r['source_version_sha256'] for r in rows}
    audit={'episodes':rows,'different_source_versions':len(versions),'previous_studies_verified':True,
           'pipette_unchanged':True,'scope':'interactive development feasibility; not held-out success-rate evidence',
           'model_driver':'current Codex session via view_image and tool calls; external unattended VLM service not implemented',
           'model_latency_in_physics':False}
    write_json(output/'completion_audit.json',audit)
    lines=['# 分阶段固定相机与腕部图像反馈：开发验证','',
           '当前会话模型实际查看 RGB 图像，批准粗接近、判断局部证据不足后启用腕部图像，再逐步选择修正、下降、合爪、抬升和保持。腕部输入仅 RGB，未向控制器提供其位姿、内参或深度。', '',
           '| 开发记录 | 位置 | 源码版本 | 原评估结果 | 仿真动作秒数 | 模型决定数 |',
           '|---|---|---|---|---:|---:|']
    for row in rows:
        lines.append(f"| {row['run']} | {row['layout']} | {row['source_version_sha256'][:10]} | {'成功' if row['success'] else '失败'} | {row['simulation_seconds']:.3f} | {row['model_decisions']} |")
    lines += ['', '按源码版本分组：', '']
    for version in sorted(versions):
        subset=[r for r in rows if r['source_version_sha256']==version]
        lines.append(f"- `{version[:10]}`：{sum(r['success'] for r in subset)}/{len(subset)} 个开发验证成功。")
    lines += ['', '逐次看图和动作依据：', '']
    for row in rows:
        relative=Path(row['run']).relative_to('results')
        lines.append(f"- [{row['run']}]({Path('..')/relative/'VISUAL_TIMELINE.md'})")
    lines += ['', '不同开发版本分开保存，不混算成同一冻结策略的成功率。这些是用于实现和调试的开发位置，不能与上一轮 19/20 相减推断成功率提升。', '',
              '首例发现原控制器的 6 mm 提前结束容差会使毫米级试探尚未到位；通过保持目标后再观察完成抓取。第二版错误地将微调到位要求也用于带载抬升，因 4.28 mm 误差报错，保留为失败。后续版本仅对张开夹爪时的横向小步增加精确到位等待，竖直下降和带载抬升沿用原容差。', '',
              '每次模型决定保存于对应 model_decisions/，含 measurement_id、实际图像路径、SHA-256、简短视觉依据和执行结果；对应图像、model_packet.json、trace.jsonl、源码快照与评估结果均保留。完成审计核对了阶段顺序、腕部字段、模型图像来源、单次合爪、动作上限与成功判据。', '',
              '固定相机粗定位仍使用既有 RGB-D 标定。图像反馈阶段的横向方向可由小幅试探及图像变化建立，不依赖腕部外参；机器人自身位置只用于运动与到位反馈。真实机器人也可使用标定与关节状态推算相机位姿，但这不是本轮腕部控制器的输入。', '',
              '模型推理期间仿真物理暂停，7 秒限制仍是原仿真动作预算；不能将此结果当作实时真机延迟验证。工具交互由当前模型会话驱动，尚未封装为脱离会话自动运行的 VLM 服务。', '',
              '完整流程与复现方法见 ../../staged/STUDY.md。', '']
    (output/'REPORT.md').write_text('\n'.join(lines))
    print(json.dumps(audit,ensure_ascii=False,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--runs',nargs='+',required=True)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    report(args.runs,args.output)
