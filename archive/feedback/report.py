"""Audit actual paired executions and retain compact numerical conclusions."""
import argparse
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
import shutil
import numpy as np
from ablation.io import sha256, write_json
from cap.equipment import ROOT, inventory
from feedback.run import STUDY, LAYOUTS, verify
from feedback.bridge import allowed_views


def wilson(k,n):
    z=1.959963984540054
    p=k/n
    center=(p+z*z/(2*n))/(1+z*z/n)
    half=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
    return [center-half,center+half]


def audit(run, prune=False):
    result=json.loads((run/'result.json').read_text())
    assert result['manifest_sha256']==sha256(STUDY/'manifest.json')
    trace=[json.loads(s) for s in (run/'trace.jsonl').read_text().splitlines()]
    obs={e['result']['measurement_id']:e['result'] for e in trace if e['op']=='observe' and 'result'in e}
    decisions=[json.loads(p.read_text()) for p in sorted((run/'model_decisions').glob('*.json'))]
    mode=result['mode']; enabled=mode=='all'; coarse=False; handoff=None
    for event in trace:
        if event['op']=='coarse_complete' and 'result'in event:coarse=True
        if event['op']=='enable_wrist':
            assert mode=='adaptive' and coarse and not enabled
            enabled=True
            handoff=obs[event['args']['measurement_id']]['robot']['elapsed_sim_s']
        if event['op']=='observe' and 'result'in event:
            o=event['result']
            if o.get('internal'):continue
            assert list(o['cameras'])==allowed_views(mode,enabled)
            for key,camera in o['cameras'].items():
                if not event['args'].get('geometry') or key!='top':assert set(camera)=={'rgb'}
            if event['args'].get('geometry'):
                assert not coarse
                assert all(key=='top' or set(camera)=={'rgb'} for key,camera in o['cameras'].items())
    consumed=set()
    for d in decisions:
        mid=d['measurement_id']
        assert mid in obs and mid not in consumed
        consumed.add(mid)
        assert d['inspected_views']==list(obs[mid]['cameras'])
        assert d['visual_reason'].strip()
        assert 'execution_result'in d or 'execution_error'in d
        for key,e in d['image_evidence'].items():
            assert e['path']==obs[mid]['cameras'][key]['rgb']
            assert sha256(e['path'])==e['sha256']
        if d['action']=='move':
            v=np.array(d['xyz_m'])
            assert np.linalg.norm(v)<=.02+1e-9 and np.linalg.norm(v[:2])<=.006+1e-9
            assert any(e['op']=='move_relative' and e['args']['measurement_id']==mid and np.allclose(e['args']['xyz_m'],v) for e in trace)
    assert sum(e['op']=='close_gripper' for e in trace)<=1
    assert result['task_retries']==0 and result['elapsed_sim_s']<=7+1e-6
    if result['success']:
        assert not result['action_error'] and not any('error'in e for e in trace)
        m=result['metrics']
        assert m['height_delta']>.02 and m['above_hold_s']>=.5 and m['max_tilt_deg']<=35
    archives=json.loads((run/'depth_archive.json').read_text())
    for entry in archives.values():
        with gzip.open(run/entry['archive'],'rb') as stream:
            assert hashlib.sha256(stream.read()).hexdigest()==entry['sha256_raw']
    row={k:result[k] for k in ['layout','mode','success','reason','elapsed_sim_s','wall_seconds','interaction_wall_seconds']}
    row.update(model_decisions=len(decisions),model_input_images=sum(len(d['inspected_views']) for d in decisions),
               wrist_input_images=sum('wrist'in d['inspected_views'] for d in decisions),
               review_wall_seconds=sum(d['review_wall_seconds'] for d in decisions),
               wrist_handoff_sim_s=handoff,
               lateral_corrections=int(sum(d['action']=='move' and np.linalg.norm(d['xyz_m'][:2])>0 for d in decisions)),
               errors=[e['error'] for e in trace if 'error'in e],raw_evidence_verified_before_pruning=True)
    write_json(run/'compact_metrics.json',row)
    if prune:
        removed=0
        for name in ['observations','replies','requests']:
            folder=run/name
            if folder.exists():
                removed+=sum(p.stat().st_size for p in folder.rglob('*') if p.is_file())
                shutil.rmtree(folder)
        log=run/'simulator.log'
        if log.exists():removed+=log.stat().st_size;log.unlink()
        write_json(run/'pruning.json',{'bytes_removed':removed,'raw_images_depth_removed':True,
                   'audit_completed_first':True,'retained':'result, compact metrics, textual decisions and SHA-256, trace'})
    return row


def report(prune=False):
    manifest=verify()
    for name,digest in manifest['files'].items():
        assert sha256(STUDY/'source_snapshot'/name)==digest
    layouts=json.loads(LAYOUTS.read_text())['placements']
    previous=[]
    for filename in ['layouts.json','multiview_layouts_20261106.json']:
        previous.extend(p['group_offsets']['tube_and_rack'] for p in json.loads((ROOT/'config'/filename).read_text())['placements'])
    distances=[]
    for row in layouts:
        xyz=np.array(row['group_offsets']['tube_and_rack'])
        distances.append(min(float(np.linalg.norm(xyz-np.array(p))) for p in previous))
        previous.append(xyz.tolist())
    assert min(distances)>=.015
    assert inventory()==json.loads((STUDY/'pipette_before.json').read_text())
    rows=[]
    for item in manifest['schedule']:
        run=STUDY/item['mode']/item['layout']
        if (run/'pruning.json').exists():rows.append(json.loads((run/'compact_metrics.json').read_text()))
        else:rows.append(audit(run,prune))
    assert len(rows)==18
    summary={}
    for mode in ['fixed','all','adaptive']:
        subset=[r for r in rows if r['mode']==mode]
        k=sum(r['success'] for r in subset);n=len(subset)
        summary[mode]={'successes':k,'episodes':n,'success_rate':k/n,'wilson_95':wilson(k,n)}
        for name in ['elapsed_sim_s','wall_seconds','interaction_wall_seconds','model_decisions','model_input_images','wrist_input_images']:
            summary[mode]['mean_'+name]=sum(r[name] for r in subset)/n
        summary[mode]['wrist_enabled_episodes']=sum(r['wrist_input_images']>0 for r in subset)
    pairs={}
    for a,b in [('fixed','all'),('fixed','adaptive'),('all','adaptive')]:
        arows={r['layout']:r for r in rows if r['mode']==a};brows={r['layout']:r for r in rows if r['mode']==b}
        aonly=sum(arows[k]['success'] and not brows[k]['success'] for k in arows)
        bonly=sum(brows[k]['success'] and not arows[k]['success'] for k in arows)
        n=aonly+bonly
        p=min(1.,2*sum(math.comb(n,i) for i in range(min(aonly,bonly)+1))/2**n) if n else 1.
        pairs[a+'_vs_'+b]={'first_only_success':aonly,'second_only_success':bonly,'mcnemar_exact_two_sided_p':p,
                           'success_rate_difference_second_minus_first':summary[b]['success_rate']-summary[a]['success_rate']}
    write_json(STUDY/'analysis.json',{'summary':summary,'paired_comparisons':pairs,'episodes':rows,
               'scope':'six new positions, current-session model feedback, exploratory paired comparison'})
    write_json(STUDY/'completion_audit.json',{'completed_episodes':18,'all_new_positions':True,'same_frozen_sources':True,
               'source_snapshot_verified':True,'minimum_actual_layout_separation_m':min(distances),
               'pipette_unchanged':True,'camera_schedules_verified':True,'image_hashes_verified_before_pruning':True,
               'independent_evaluator_and_zero_retries_verified':True,
               'raw_images_retained':all((STUDY/r['mode']/r['layout']/'observations').exists() for r in rows),
               'limitations':['small sample','same model session retains context','physics paused during reasoning','position-only variation']})
    with (STUDY/'episodes.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    lines=['# 固定、全程三视角与按需腕部反馈：新位置配对实验','',
           '6 个与旧位置至少相隔 15 mm 的新位置，各执行三组，共 18 次。使用同一冻结控制器、同一粗定位、同一模型会话、原 7 秒动作预算、一次抓取且零重试。', '',
           '| 条件 | 成功 | 平均仿真秒数 | 平均模型决定数 | 平均输入图像数 | 平均腕部图像数 | 平均交互墙钟秒数 |',
           '|---|---:|---:|---:|---:|---:|---:|']
    for mode in ['fixed','all','adaptive']:
        s=summary[mode]
        lines.append(f"| {mode} | {s['successes']}/6 | {s['mean_elapsed_sim_s']:.3f} | {s['mean_model_decisions']:.2f} | {s['mean_model_input_images']:.2f} | {s['mean_wrist_input_images']:.2f} | {s['mean_interaction_wall_seconds']:.1f} |")
    if all(s['successes']==6 for s in summary.values()):
        all_s=summary['all']; adaptive_s=summary['adaptive']
        wrist_reduction=1-adaptive_s['mean_wrist_input_images']/all_s['mean_wrist_input_images']
        image_change=adaptive_s['mean_model_input_images']/all_s['mean_model_input_images']-1
        lines+=['', '结论：本轮三个条件均成功，没有观察到腕部相机或按需切换带来的成功率提升。三组各自的 Wilson 95% 区间均为 61.0%–100%，样本不足以证明等效。', '',
                f'按需组相比全程三视角，平均腕部图像减少 {wrist_reduction:.1%}，但平均总输入图像增加 {image_change:.1%}，且每例多一次模型决定。独立启用与重新观察抵消了早期少看腕部的输入节省，因此本实现未显示总输入效率收益；没有据此推断 token 或实际算力变化。', '',
                f"按需组 {adaptive_s['wrist_enabled_episodes']}/6 次最终都启用了腕部，其中 new_03 在先下降一步后才启用；本样本未验证到无需腕部而直接完成的按需分支。固定相机组始终没有腕部输入且全部成功，说明这些清洁位置变化尚不足以凸显腕部价值。"]
    lines+=['','fixed 每次只看两个固定视角；all 从初始观察到结束均看三个视角；adaptive 在粗接近后由模型看固定图像判断是否启用腕部，启用需要一次额外决定和重新观察。腕部始终仅 RGB，不提供外参、内参或深度。', '',
            '| 位置 | fixed | all | adaptive |','|---|---|---|---|']
    for layout in dict.fromkeys(r['layout'] for r in rows):
        lookup={r['mode']:r for r in rows if r['layout']==layout}
        cells=['成功' if lookup[m]['success'] else '失败：'+lookup[m]['reason'] for m in ['fixed','all','adaptive']]
        lines.append('| '+layout+' | '+' | '.join(cells)+' |')
    lines+=['','配对比较（探索性，未做多重比较校正）：','']
    for key,p in pairs.items():lines.append(f"- {key}：成功率差 {p['success_rate_difference_second_minus_first']:+.1%}，精确 McNemar p={p['mcnemar_exact_two_sided_p']:.4g}。")
    lines+=['','样本量只有 6 个位置，无法证明方法普遍更优或等效。模型未更新权重，但跨运行保留会话上下文；六种运行次序各一次，只能缓和顺序效应。冻结的是控制代码与规则，模型不是独立、无历史的重采样服务。独立复位的物理渲染并非逐位确定，个别初始粗定位有约毫米级差异。', '',
            '运行说明：首次启动时修正了粗定位接口的相机字典范围，发生在任何模型看图和动作之前，变更记录在 manifest.setup_amendment；未改定位算法或控制器。fixed/new_02 曾因长时间会话中断失去仿真进程，仅完成初始观察、未执行动作、没有评估结果；该次单独保存在 interrupted_before_motion_fixed_new_02，不计为完整试验，后续按原冻结代码重新启动该条件。', '',
            '模型推理期间仿真暂停。墙钟包含工具通信与会话调度，不代表真机实时控制延迟。输入图像数是高层模型查看的图像数量，决定数不是独立神经网络 API 调用的精确计数；本实验没有测量实际 token、能耗或渲染开销。', '',
            '完成前核对了图像哈希、视角可见性、逐次动作和独立评估器。按用户要求清理原始图片、深度及重复通信文件，保留结论、逐次指标、模型文字决定、图像哈希、动作轨迹和必要代码。清理后不能重做原始图像审计。','']
    (STUDY/'REPORT.md').write_text('\n'.join(lines))
    print(json.dumps({'summary':summary,'paired_comparisons':pairs},ensure_ascii=False,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--prune',action='store_true');args=parser.parse_args()
    report(args.prune)
