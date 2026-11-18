"""Frozen 100-seed formal batch for the centrifuge tube transfer task."""
import hashlib, json, sys, time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from platform_adapter.autobio_transfer import TransferAdapter, AutoBioV2Controller
from robot_base.evaluation import wilson_interval
from robot_base.experiment import _read, _utc
from robot_base.io import sha256, write_json
from robot_base.qualification import verify_qualification
from robot_base.session import RobotSession
from tasks import transfer_console as console
BATCH=ROOT/'results/transfer_tube/test_seed200_100'
RUN=ROOT/'results/transfer_tube/run'
QUAL=ROOT/'results/transfer_tube/calibration/qualification.json'
TOOL=dict(position_m=[0,0,0],quaternion_wxyz=[1,0,0,0])

def initialize():
    if BATCH.exists(): return
    freeze=_read(RUN/'freeze.json'); definition=_read(RUN/'experiment.json')
    ids=[f'test_{seed}' for seed in range(200,300)]
    BATCH.mkdir(parents=True)
    write_json(BATCH/'batch.json',dict(protocol='AGENTS.md + DEVELOPMENT_AND_TESTING.md',task='Transfer centrifuge tube',phase='test',planned_rounds=100,seeds=list(range(200,300)),layouts=ids,original_deadline_s=15,development_budget_s=15,required_verdict='tube_seated_released_withdrawn_stable',reference_mode='frozen_reference',reference_weights=dict(success=.9,failure=.1),reference_cases=dict(success=freeze['first_success'],failure=None),failure_reference_shortage='No comparable transfer failure; record as shortage and do not invent one',review_source='self_reviewed',parent_freeze_sha256=sha256(RUN/'freeze.json'),frozen_sources=freeze['sources'],policy=freeze['policy'],gpu_retry=dict(max_infrastructure_retries=100,minimum_interval_s=60,scope='GPU/runtime initialization failure only; retain each attempt'),started_epoch=time.time()))
    write_json(BATCH/'progress.json',dict(planned=100,started=0,scored=0,successes=0,incomplete=100,gpu_retries=0))

def verify_frozen(cfg):
    if sha256(RUN/'freeze.json')!=cfg['parent_freeze_sha256']: raise RuntimeError('Parent freeze changed')
    for name,digest in cfg['frozen_sources'].items():
        if sha256(ROOT/name)!=digest: raise RuntimeError(f'Frozen source changed: {name}')
    if hashlib.sha256(__import__('inspect').getsource(console.policy).encode()).hexdigest()!=cfg['policy']['sha256']: raise RuntimeError('Frozen policy changed')

def update_summary():
    cfg=_read(BATCH/'batch.json'); rows=[_read(p) for p in sorted((BATCH/'episodes').glob('*/attempt_*/episode.json'))]
    scored=[r for r in rows if r.get('evaluation_started') and r.get('status')=='completed']
    successes=sum(bool(r.get('score',{}).get('success_within_original_deadline')) for r in scored)
    summary=dict(planned_tests=100,started=len({r['layout_id'] for r in rows}),attempts=len(rows),scored_tests=len(scored),successes=successes,failures=sum(not r.get('score',{}).get('success_within_original_deadline') for r in scored),incomplete_tests=100-len(scored),infrastructure_failures=sum(r.get('status')=='infrastructure_error' for r in rows),execution_errors=sum(r.get('status')=='execution_error' for r in rows),success_rate=successes/len(scored) if scored else None,confidence_interval_95=wilson_interval(successes,len(scored)),test_wall_s=sum(r.get('wall_s',0) for r in rows),latest_update_epoch=time.time(),reference_mode=cfg['reference_mode'],review_source=cfg['review_source'])
    write_json(BATCH/'summary.json',summary);write_json(BATCH/'progress.json',summary);return summary

def run(seed):
    cfg=_read(BATCH/'batch.json'); layout=f'test_{seed}'
    if layout not in cfg['layouts']: raise ValueError('Undeclared seed')
    verify_frozen(cfg); base=BATCH/'episodes'/layout; base.mkdir(parents=True,exist_ok=True)
    prior=sorted(base.glob('attempt_*/episode.json'))
    if prior and _read(prior[-1]).get('status') not in ('infrastructure_error',): raise RuntimeError('Round already attempted or has a nonretryable result')
    if len(prior)>cfg['gpu_retry']['max_infrastructure_retries']: raise RuntimeError('Retry limit reached')
    if prior:
        wait_until=_read(prior[-1])['finished_epoch']+60
        while time.time()<wait_until: time.sleep(min(1,wait_until-time.time()))
    epdir=base/f'attempt_{len(prior):03d}';epdir.mkdir();channel=epdir/'channel';channel.mkdir()
    console.CHANNEL=channel
    ep=dict(phase='test',layout_id=layout,seed=seed,status='running',started_epoch=time.time(),evaluation_started=False,parent_freeze_sha256=cfg['parent_freeze_sha256'],frozen_sources=cfg['frozen_sources'],policy=cfg['policy'])
    write_json(epdir/'episode.json',ep);adapter=None;session=None;started=time.monotonic()
    try:
        adapter=TransferAdapter();arm=AutoBioV2Controller(adapter,TOOL,gripper=adapter);verify_qualification(QUAL,arm,console.IDENTITY,require_gripper=True)
        adapter.reset(layout,epdir);initial=adapter.sim_time_s();ep['evaluation_started']=True
        def record(event):
            event['recorded_utc']=_utc(time.time())
            with (epdir/'events.jsonl').open('a') as f:f.write(json.dumps(event,allow_nan=False)+'\n')
        session=RobotSession(arm,adapter,record=record,allow_gripper=True,max_grasp_attempts=2,deadline_sim_s=initial+15)
        console.policy(session);before=adapter.sim_time_s();native=adapter.evaluate();obs=session.observe(['table_cam_front','table_cam_left']);write_json(channel/'review_observation.json',obs)
        print(f'WAITING REVIEW {layout}',flush=True);review=console.receive(channel/'review.json')
        from robot_base.experiment import VisualReview
        from robot_base.evaluation import score_episode
        visual=VisualReview(review['verdict'],tuple(c['rgb'] for c in obs['cameras'].values()),'self_reviewed')
        score=score_episode(evaluator_passed=native['passed'],action_error=session.action_failed,elapsed_sim_s=before-initial,original_deadline_s=15,development_budget_s=15,visual_verdict=visual.verdict,required_verdict='tube_seated_released_withdrawn_stable',visual_evidence=visual.evidence,review_source='self_reviewed')
        ep.update(status='completed',evaluator=native,visual_review=dict(verdict=visual.verdict,evidence=list(visual.evidence),source=visual.source),score=score)
    except Exception as exc:
        msg=f'{type(exc).__name__}: {exc}';is_gpu=any(x in msg.lower() for x in ('egl','cuda','gpu','context creation','renderer'))
        ep.update(status='infrastructure_error' if is_gpu and not ep.get('evaluation_started') else 'execution_error',reason=msg)
        raise
    finally:
        if session:session.close()
        if adapter:adapter.close()
        ep.update(finished_epoch=time.time(),wall_s=time.monotonic()-started);write_json(epdir/'episode.json',ep);channel.rename(epdir/'decisions');update_summary()
    print(json.dumps(ep.get('score',{})),flush=True)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('seed',type=int,nargs='?');args=parser.parse_args();initialize()
    if args.seed is None: print(json.dumps(update_summary(),indent=2))
    else: run(args.seed)
