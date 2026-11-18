"""Audit first-round recovery evidence and optionally prune terminal raw data."""
import argparse
from datetime import datetime,timezone
import gzip
import json
from pathlib import Path
import numpy as np
from PIL import Image
from ablation.io import write_json,sha256
from cap.equipment import ROOT,inventory
from modular.perception import point_from_pixel,point_from_region
from recovery.run import BASE,CONFIG,TASKS,verify_base

OUT=ROOT/'results/recovery_round1'
NAMES=dict(zip(TASKS,['取试管','移液器转移','试管放天平','培养皿取出']))


def read(p):return json.loads(Path(p).read_text())


def lines(p):
    if p.exists():return [json.loads(s) for s in p.read_text().splitlines() if s.strip()]
    with gzip.open(str(p)+'.gz','rt') as stream:return [json.loads(s) for s in stream if s.strip()]


def audit(run):
    assert (run/'result.json').exists(),'Do not audit or prune a running episode'
    manifest=read(run/'source_manifest.json');result=read(run/'result.json')
    assert manifest['base_release']==result['base_release']==BASE
    assert manifest['base_files']==verify_base()
    assert manifest['layouts_sha256']==sha256(CONFIG)
    assert read(run/'private/layout.json') in read(CONFIG)['placements']
    assert all(sha256(run/'source_snapshot'/p)==h for p,h in manifest['overlay_files'].items())
    decisions=[read(p) for p in sorted((run/'decisions').glob('*.json'))]
    state=read(run/'recovery_state.json');assert state['phase']=='finished'
    assert 1<=len(state['attempts'])<=2
    assert len(state['events'])==len(decisions)
    for e,d in zip(state['events'],decisions):
        assert e['measurement_id']==d['measurement_id'] and e['generated_steps']==d['steps']
        assert e['visual_reason']==d['visual_reason']
    trace=lines(run/'trace.jsonl')
    assert sum(r['op']=='start_evaluation' for r in trace)==1
    assert set(r['op'] for r in trace)<={'start_evaluation','observe','capabilities','state','move_relative',
        'move_continuous','rotate_tool','open_gripper','close_gripper','hold','finish'}
    official=read(run/'private/evaluation.json');deadline=read(run/'private/original_deadline.json')
    assert result['metrics']==official['metrics']
    assert result['success']==(official['success'] and not (run/'controller_error.json').exists())
    assert result['original_deadline_success']==bool(deadline['success'] and not deadline['action_error'])
    assert deadline['elapsed_sim_s']<=min(result['elapsed_sim_s'],result['original_timeout_sim_s'])+1/60+1e-6
    assert result['elapsed_sim_s']<=result['recovery_budget_sim_s']+1e-6
    tracked=[run/'result.json',run/'source_manifest.json',run/'recovery_state.json',run/'skills.jsonl',
             run/'private/evaluation.json',run/'private/original_deadline.json']+sorted((run/'decisions').glob('*.json'))
    digests={str(p.relative_to(run)):sha256(p) for p in tracked}
    if (run/'raw_pruned.json').exists():
        saved=read(run/'audit.json');assert saved['record_sha256']==digests
        return saved
    mids=set();image_checks=ground_checks=0
    for d in decisions:
        mid=d['measurement_id'];assert mid not in mids;mids.add(mid)
        assert d['origin']=='current Codex session, actual image review'
        o=read(run/'observations'/mid/'observation.json')
        assert set(o)=={'measurement_id','robot','cameras'} and d['inspected_views']==['top','main']
        for name,evidence in d['image_evidence'].items():
            assert evidence['path']==o['cameras'][name]['rgb']
            assert sha256(evidence['path'])==evidence['sha256']
            with Image.open(evidence['path']) as im:im.verify()
            image_checks+=1
        ground=[s for s in d['steps'] if s['skill']=='ground']
        measured=[s for s in d['executed_steps'] if s['skill']=='ground']
        for request,executed in zip(ground,measured):
            a=request['args']
            if 'box' in a:value=point_from_region(o,a['view'],a['pixel'],a['box'],a.get('band_m',.008))
            else:value=point_from_pixel(o,a['view'],a['pixel'],a.get('radius',2),a.get('quantile',.5),
                a.get('depth_pixel'),a.get('max_spread_m',.03))
            assert value==executed['result'];ground_checks+=1
    for attempt in state['attempts']:
        assert attempt['start_measurement'] in mids
    if len(state['attempts'])==2:
        first,second=state['attempts']
        assert any(v['verdict'] in {'empty','lost'} for v in first['verifications'])
        assert second['change_reason'] and first['start_measurement']!=second['start_measurement']
        prior=[e for e in state['events'] if e.get('automatic_recovery')]
        assert prior and prior[0]['generated_steps'][-1]=={'skill':'gripper','args':{'closed':False}}
        assert np.linalg.norm(np.array(second['grasp_args']['point_world_m'])-first['grasp_args']['point_world_m'])>=.003
    data={'audited_utc':datetime.now(timezone.utc).isoformat(),'record_sha256':digests,
          'image_hash_checks':image_checks,'grounding_recomputations':ground_checks,
          'single_evaluation_start':True,'base_v2_exact':True,'attempts':len(state['attempts']),
          'actual_image_review_origin_recorded':True,'raw_available_at_audit':True,
          'hashes_do_not_independently_prove_model_review_or_recover_deleted_images':True}
    write_json(run/'audit.json',data);return data


def prune(run):
    if (run/'raw_pruned.json').exists():return read(run/'raw_pruned.json')
    assert (run/'audit.json').exists() and (run/'result.json').exists()
    candidates=[p for p in (run/'observations').glob('*/*') if p.suffix in {'.png','.npy','.gz'}]
    candidates+=list((run/'requests').glob('*'))+list((run/'replies').glob('*'))
    removed=0;count=0
    for p in candidates:
        if p.is_file():removed+=p.stat().st_size;count+=1;p.unlink()
    p=run/'trace.jsonl'
    if p.exists():
        original=p.read_bytes();compressed=gzip.compress(original,compresslevel=6)
        assert gzip.decompress(compressed)==original
        Path(str(p)+'.gz').write_bytes(compressed);p.unlink()
    data={'utc':datetime.now(timezone.utc).isoformat(),'files_removed':count,'bytes_removed':removed,
          'audit_before_prune_sha256':sha256(run/'audit.json'),'raw_images_and_depth_deleted':True}
    write_json(run/'raw_pruned.json',data);return data


def main(do_prune=False):
    verify_base();assert inventory()==read(OUT/'pipette_before.json')
    assert not (ROOT/'releases/modular_skills_v1').exists()
    folders=sorted(p.parent for p in OUT.glob('*/*/result.json'))
    expected={(r['task'],r['id']) for r in read(CONFIG)['placements']}
    assert {(read(p/'result.json')['task'],p.name) for p in folders}==expected
    audits=[audit(p) for p in folders];episodes=[]
    for p in folders:
        r=read(p/'result.json');s=read(p/'recovery_state.json');attempts=s['attempts']
        first=attempts[0].get('verifications',[])
        episodes.append({'task':r['task'],'layout':r['layout'],'condition':r['condition'],
            'success':r['success'],'sim_s':r['elapsed_sim_s'],'attempts_started':len(attempts),
            'gripper_close_calls':sum(x['op']=='close_gripper' for x in lines(p/'trace.jsonl')),
            'first_grasp_visually_held':bool(first and first[0]['verdict']=='held'),
            'retry_recovered':bool(len(attempts)==2 and any(v['verdict']=='held' for v in attempts[1].get('verifications',[]))),
            'original_deadline_state_success':r['original_deadline_success'],
            'finished_within_original_timeout':r['elapsed_sim_s']<=r['original_timeout_sim_s']+1e-6,
            'strict_original_success':bool(r['success'] and r['original_deadline_success'] and r['elapsed_sim_s']<=r['original_timeout_sim_s']+1e-6),
            'reason':r['reason'],'run':str(p.relative_to(ROOT)),
            'execution_error':s.get('execution_error')})
    natural=[r for r in episodes if r['condition']=='natural'];probe=[r for r in episodes if r['condition']!='natural']
    assert len(natural)==4 and len(probe)==1
    analysis={'base_release':BASE,'active_tasks':TASKS,'closing_task_excluded':True,'v1_release_deleted':True,
        'natural_episodes':4,'natural_task_successes':sum(r['success'] for r in natural),
        'natural_first_grasp_visually_held':sum(r['first_grasp_visually_held'] for r in natural),
        'natural_empty_grasp_recovery_rate':None,
        'natural_recovery_sample_note':'No natural empty grasp was followed by a retry; execution errors stop conservatively.',
        'controlled_probes':1,'controlled_retry_recoveries':sum(r['retry_recovered'] for r in probe),
        'controlled_probe_separate_from_natural_success_rate':True,
        'image_hash_checks':sum(a['image_hash_checks'] for a in audits),
        'grounding_recomputations':sum(a['grounding_recomputations'] for a in audits),
        'pipette_inventory_unchanged':True,'inventory_files':len(read(OUT/'pipette_before.json')),
        'overlay_hashes_identical_across_episodes':all(read(p/'source_manifest.json')['overlay_files']==read(folders[0]/'source_manifest.json')['overlay_files'] for p in folders),
        'budget_rule':'platform_task_deadline','not_comparable_to_previous_frozen_first_attempt_rates':True,
        'visual_verdict_provider':'current model session, not an unattended visual classifier',
        'episodes':episodes}
    write_json(OUT/'analysis.json',analysis)
    import csv
    with (OUT/'episodes.csv').open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=list(episodes[0]));w.writeheader();w.writerows(episodes)
    text=['# v2 四任务：首轮抓取恢复尝试','',
        '当前只运行取试管、移液器转移、天平放置、培养皿取出。关盖从当前任务组合中移除，冻结版 modular_skills_v1 已删除；原结果仅保留为历史记录。所有回合共享未改动的 v2 运动、感知和夹取代码，新增恢复调度层独立记录源码哈希与快照。','',
        '| 条件 / 任务 | 最终任务成功 | 开始抓取尝试 | 动作秒数 | 原时限内结束且成功 |',
        '|---|---|---:|---:|---|']
    for r in episodes:
        name=NAMES[r['task']] if r['condition']=='natural' else '受控空抓恢复验证（试管）'
        text.append(f"| {name} | {'是' if r['success'] else '否'} | {r['attempts_started']} | {r['sim_s']:.3f} | {'是' if r['strict_original_success'] else '否'} |")
    text+=['','四个自然回合中，试管成功；移液器在接近阶段不收敛，天平在盘面上方接近阶段不收敛，培养皿退出时终点误差 3.76 cm 且丢失夹持。这些执行异常保留为失败，没有清除错误或重置评估器后强行继续。', '',
        '受控验证明确向首个抓取目标添加横向偏移：第一次夹爪闭合但试管未随动，模型根据实际图像判为空抓；程序自动退离并张爪，新图像重新定位后第二次夹取成功。该回合用于验证恢复流程可执行，不计入自然成功率，也不能据此声称自然空抓恢复率为 100%。', '',
        '当前执行入口统一采用各任务原始时限，并保存截止评估快照。以下历史回合按其原始记录审计。受控验证在原 7 秒快照已满足任务条件，但完整回合结束于 7.117 秒，因此“原时限内结束且成功”仍记否。首次抓取成功、最终任务成功、时限快照达标和在原时限内结束分别记录。', '',
        '四个自然回合中三个曾被视觉确认持有物体，但只有一个完成整个任务；夹取成功不等于搬运或放置成功。本轮没有自然空抓后重试的样本，无法估计自然恢复成功率。这里是五回合开发验证，没有配对单次组，不与旧位置、旧时限的成功率直接比较。', '',
        '恢复状态机：尝试 → 必须视觉验证 → 持有则继续；空抓或丢失且仍有预算时自动退离张爪 → 新观测定位 → 修正目标或姿态后再试。最多两次抓取，禁止原样盲重试，无法确认及执行异常时停止。视觉语义判断与修正选点仍由当前实际看图的模型提供，程序负责调度、检查和次数限制。', '',
        f"清理前审计核对 {analysis['image_hash_checks']} 次图像哈希引用与 {analysis['grounding_recomputations']} 次深度定位；每回合只启动一次评估，平台盘点文件保持一致。原始图片和深度核验后清理，保留决定、指标、锚点、源码快照和压缩操作轨迹；哈希不能恢复被删除的图片。", '',
        '详细数值见 [analysis.json](analysis.json)、[episodes.csv](episodes.csv)。执行接口见 [recovery/README.md](../../recovery/README.md)。下一轮需要分别处理位置不收敛与皿沿接触保持，再开展自然失败的配对恢复评估。']
    (OUT/'REPORT.md').write_text('\n'.join(text)+'\n')
    if do_prune:
        removed=[prune(p) for p in folders]
        write_json(OUT/'space_cleanup.json',{'episodes':len(removed),'files_removed':sum(r['files_removed'] for r in removed),
            'bytes_removed':sum(r['bytes_removed'] for r in removed),'all_terminal':True,'audited_before_pruning':True})
    print(json.dumps({'natural_successes':analysis['natural_task_successes'],'natural_episodes':4,
        'controlled_probe_recovered':analysis['controlled_retry_recoveries'],'v1_removed':True,
        'base_v2_exact':True,'pruned':do_prune},ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--prune',action='store_true');main(p.parse_args().prune)
