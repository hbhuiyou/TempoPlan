"""Persistent task wall-clock accounting, including model thinking and code writing."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import time
from ablation.io import write_json
from cap.equipment import ROOT, add_pipette

STUDY = ROOT/'results/generalization_20261110'
EXCLUDED = {'open_the_centrifuge_lid', 'place_the_conical_flask_on_the_orbital_shaker'}
LABELS = {
    'pick_up_the_tube':'取试管', 'pick_up_the_pipette':'移液器转移',
    'close_the_centrifuge_lid':'关闭离心机盖', 'take_out_the_petri_dish':'从培养箱取培养皿',
    'place_the_petri_dish':'放置培养皿',
    'place_the_centrifuge_tube_on_the_balance':'离心管放天平',
    'place_the_pipette_on_the_pipette_stand':'移液器放支架',
    'take_the_centrifuge_tube_from_the_balance':'从天平取离心管',
    'open_the_water_bath_lid':'打开水浴锅盖',
    'close_the_spectrophotometer':'关闭分光光度计',
    'microscope_observation':'显微镜观察',
    'grasp_erlenmeyer_flask_from_orbital_shaker':'从摇床取锥形瓶'}


def stamp():
    return {'utc':datetime.now(timezone.utc).isoformat(), 'wall_ns':time.time_ns(),
            'monotonic_ns':time.monotonic_ns(),
            'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip()}


def seconds(start,end):
    key='monotonic_ns' if start['boot_id']==end['boot_id'] else 'wall_ns'
    value=(end[key]-start[key])/1e9
    if value<0: raise ValueError('Clock moved backwards; manual timing audit required')
    return value


def initialize():
    STUDY.mkdir(parents=True,exist_ok=True)
    path=STUDY/'timing.json'
    if path.exists(): return
    add_pipette()
    from Data.task_registry import TASK_PRESETS,get_task_timeout_seconds
    prior={'pick_up_the_tube','pick_up_the_pipette','take_out_the_petri_dish',
           'place_the_centrifuge_tube_on_the_balance','close_the_centrifuge_lid'}
    tasks={k:{'label':LABELS[k], 'robot':p.robot_id,'original_budget_sim_s':get_task_timeout_seconds(p),
              'prior_tests':k in prior,'status':'not_started','started':None,'finished':None,'episodes':[]}
           for k,p in TASK_PRESETS.items() if k not in EXCLUDED}
    write_json(path,{'created':stamp(),'excluded':sorted(EXCLUDED),'tasks':tasks,'segments':[],
        'scope':'All 12 registry tasks except the two explicit exclusions; prioritize seven previously untested tasks.',
        'historical_timing':'Earlier completed development cannot be retrospectively timed. This ledger measures this round only.',
        'pre_restart':'2026-11-09 GPU discovery/preparation was interrupted; no complete per-task timer or new episode existed. Do not charge overnight wait as code generation.'})


def transition(subject,phase,note=''):
    initialize();path=STUDY/'timing.json';data=json.loads(path.read_text());now=stamp()
    if subject!='shared' and subject not in data['tasks']: raise ValueError('Task outside authorized scope')
    if data['segments'] and data['segments'][-1].get('end') is None:
        data['segments'][-1]['end']=now
    if phase!='stop':
        data['segments'].append({'subject':subject,'phase':phase,'note':note,'start':now,'end':None})
        if subject!='shared':
            t=data['tasks'][subject]
            if t['finished']:raise ValueError('Completed task cannot silently restart')
            if t['status']=='skipped_by_user':raise ValueError('User-skipped task cannot silently restart')
            t['started']=t['started'] or now
            t['status']='waiting' if phase in {'environment_wait','user_pause'} else 'in_progress'
    write_json(path,data);report()


def skip_task(task,note):
    """Explicit user scope change; retain prior time and evidence without a score."""
    transition(task,'stop',note)
    path=STUDY/'timing.json';data=json.loads(path.read_text());now=stamp()
    t=data['tasks'][task];t['status']='skipped_by_user';t['stopped_at']=now;t['skip_reason']=note
    data['excluded']=sorted(set(data['excluded'])|{task})
    data['scope']='Current registry scope excludes the original two tasks plus explicit later user skips; skipped task records are retained without counting toward required completion.'
    write_json(path,data);report()


def register_episode(task,run):
    path=STUDY/'timing.json';data=json.loads(path.read_text());run=Path(run).resolve()
    if task not in data['tasks'] or not run.is_relative_to(STUDY):raise ValueError('Invalid task/run')
    result=json.loads((run/'result.json').read_text())
    if result['task']!=task:raise ValueError('Episode belongs to a different task')
    if not any(e['run']==str(run) for e in data['tasks'][task]['episodes']):
        data['tasks'][task]['episodes'].append({'run':str(run),'success':result['success'],
            'elapsed_sim_s':result['elapsed_sim_s'],'split':result['split'],'reason':result['reason'],
            'original_evaluator_success':result.get('original_evaluator_success',result['success']),
            'visual_placement_verdict':result.get('visual_placement_verdict')})
    if result['success'] and not data['tasks'][task].get('first_success'):
        end=stamp();ns=(run/'result.json').stat().st_mtime_ns
        end['monotonic_ns']-=end['wall_ns']-ns;end['wall_ns']=ns
        end['utc']=datetime.fromtimestamp(ns/1e9,timezone.utc).isoformat()
        data['tasks'][task]['first_success']=end
    write_json(path,data);report()


def finish_task(task):
    path=STUDY/'timing.json';data=json.loads(path.read_text());t=data['tasks'][task]
    dev=[e for e in t['episodes'] if e['split']=='dev']
    tests=[e for e in t['episodes'] if e['split']=='test']
    if not dev or len(tests)!=3 or len({Path(e['run']).parent.name for e in tests})!=3:
        raise ValueError('Completion requires development plus three distinct verification layouts')
    digests=[]
    for e in tests:
        run=Path(e['run']);r=json.loads((run/'result.json').read_text())
        m=json.loads((run/'source_manifest.json').read_text())
        if r['actual_budget_sim_s']!=r['original_budget_sim_s']:
            raise ValueError('Verification must use the original time budget')
        # Bookkeeping can improve during a trial; robot code and recipes must stay fixed.
        digests.append({k:v for k,v in m['files'].items() if k!='generalization/timing.py'})
    if not all(v==digests[0] for v in digests):raise ValueError('Verification source changed between layouts')
    now=stamp()
    if data['segments'] and data['segments'][-1].get('end') is None:data['segments'][-1]['end']=now
    t['finished']=now;t['status']='tested';t['verification_successes']=sum(e['success'] for e in tests)
    write_json(path,data);report()


def report():
    path=STUDY/'timing.json';data=json.loads(path.read_text());now=stamp();rows=[]
    for task,t in data['tasks'].items():
        phases={}
        for s in data['segments']:
            if s['subject']==task:
                phases[s['phase']]=phases.get(s['phase'],0)+seconds(s['start'],s['end'] or now)
        rows.append({'task':task,**t,'phase_wall_seconds':phases,
            'elapsed_since_start_wall_s':seconds(t['started'],t['finished'] or t.get('stopped_at') or now) if t['started'] else None,
            'total_to_completion_wall_s':seconds(t['started'],t['finished']) if t['finished'] else None,
            'time_to_first_success_wall_s':seconds(t['started'],t['first_success']) if t.get('first_success') else None,
            'simulation_seconds':sum(e['elapsed_sim_s'] for e in t['episodes'])})
    shared={}
    for s in data['segments']:
        if s['subject']=='shared': shared[s['phase']]=shared.get(s['phase'],0)+seconds(s['start'],s['end'] or now)
    write_json(STUDY/'summary.json',{'as_of':now,'shared_wall_seconds':shared,'tasks':rows})
    lines=['# 剩余任务扩展与全流程计时','',
        '计时包含模型分析、编写代码、工具执行、仿真启动、看图、调试和验证；机械臂仿真秒数另外记录。',
        '最终总用时只对完成全部测试和审计的任务填写；未开始与未完成均不填零。共享准备单列，不重复计入各任务。',
        '重启前未形成逐任务计时记录，不能补造；本轮从明确开始各任务起计时，历史结果不计作本轮测试。','',
        '|任务|状态|新位置验证|初版分析/生成（秒）|启动（秒）|执行/调试墙钟（秒）|验证/记录（秒）|中断等待（秒）|动作仿真（秒）|首次成功墙钟（秒）|到完结总墙钟（秒）|本轮回合|',
        '|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    def f(v):return '—' if v is None else f'{v:.1f}'
    for r in rows:
        p=r['phase_wall_seconds'];tests=[e for e in r['episodes'] if e['split']=='test']
        score=f"{sum(e['success'] for e in tests)}/{len(tests)}" if tests else '—'
        if tests and any(e.get('visual_placement_verdict') is not None for e in tests):
            score+=f"（原判据 {sum(e.get('original_evaluator_success',e['success']) for e in tests)}/{len(tests)}）"
        status={'not_started':'未开始','in_progress':'进行中','tested':'测试完成','waiting':'等待',
            'skipped_by_user':'按用户要求跳过'}.get(r['status'],r['status'])
        lines.append('|'+ '|'.join([r['label'],status,score,
            f(p.get('analysis_and_coding')),f(p.get('startup')),f(p.get('execution_and_debugging')),
            f(p.get('verification_and_reporting')),f(p.get('interruption_wait')),
            f(r['simulation_seconds']) if r['episodes'] else '—',
            f(r['time_to_first_success_wall_s']),f(r['total_to_completion_wall_s']),str(len(r['episodes']))])+'|')
    lines.extend(['','共享准备墙钟累计：'+f(sum(shared.values()))+' 秒。',
        '任务开始后到当前的暂计时间、阶段明细、回合路径和结果见 `summary.json`；此处未完成项不会冒充完结耗时。',
        '最初明确排除：打开离心机盖、锥形瓶放轨道摇床。后续跳过项见下方；注册表没有独立烧杯任务，不新增该项。',
        '首次成功包含开发回合，不等于新位置测试通过。tested 表示测试结束，并不保证成功。',
        '首个任务包含首次搭建通用运行入口的开销；其余任务复用该入口。初版后的代码修改也可能包含在执行/调试阶段。',
        '中断等待单列，并保留在从开始到完结的真实墙钟内；不将重启等待解释为编码或机械臂动作。无可用逐项边界的历史等待不臆测拆分。'])
    skipped=[t['label'] for t in data['tasks'].values() if t['status']=='skipped_by_user']
    if skipped:lines.extend(['','后续用户明确跳过：'+ '、'.join(skipped)+'。保留已花时间，不计成功率或任务完结耗时。'])
    (STUDY/'REPORT.md').write_text('\n'.join(lines)+'\n')
    return rows


def main():
    p=argparse.ArgumentParser();p.add_argument('command',choices=['init','phase','report','episode','finish'])
    p.add_argument('--task',default='shared');p.add_argument('--phase');p.add_argument('--note',default='');p.add_argument('--run')
    a=p.parse_args();initialize()
    if a.command=='phase':transition(a.task,a.phase,a.note)
    elif a.command=='episode':register_episode(a.task,a.run)
    elif a.command=='finish':finish_task(a.task)
    else:report()
    print(STUDY/'REPORT.md')


if __name__=='__main__':main()
