"""Development-only observed action console for original 15s transfer task."""
import argparse, hashlib, json, time
from pathlib import Path
from platform_adapter.autobio_transfer import TransferAdapter, AutoBioV2Controller
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.qualification import calibrate
from robot_base.io import write_json
from robot_base.session import Action
ROOT=Path(__file__).resolve().parents[1]
RESULTS=ROOT/'results/transfer_tube'
RUN=RESULTS/'run'
CHANNEL=RESULTS/'channel'
QUAL=RESULTS/'calibration/qualification.json'
TOOL=dict(position_m=[0,0,0],quaternion_wxyz=[1,0,0,0])
IDENTITY=dict(platform='AutoBio',robot='UR5e-2f85',adapter_revision='transfer_original_insert_v1',configuration={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in ('platform_adapter/autobio.py','platform_adapter/autobio_v2.py','platform_adapter/autobio_transfer.py','tasks/transfer_assets.json')})
def receive(path):
    while not path.exists(): time.sleep(.05)
    return json.loads(path.read_text())
def policy(session):
    write_json(CHANNEL/'capabilities.json',session.capabilities())
    for i in range(40):
        obs=session.observe(['table_cam_front','table_cam_left']); write_json(CHANNEL/f'observation_{i:03d}.json',obs)
        print(f'WAITING {i} time={obs["sim_time_s"]:.3f}',flush=True)
        d=receive(CHANNEL/f'decision_{i:03d}.json')
        if d.get('measurement_id')!=obs['measurement_id']: raise ValueError('Current measurement required')
        if not d.get('reason') or not d.get('viewed_images') or not set(d['viewed_images']) <= {c['rgb'] for c in obs['cameras'].values()}: raise ValueError('Current inspected image evidence required')
        if d.get('finish'): return
        r=session.execute_plan([Action(x['name'],x.get('parameters',{})) for x in d['actions']],measurement_id=obs['measurement_id'])
        write_json(CHANNEL/f'result_{i:03d}.json',r); print([(x['action'],x['success'],x.get('stop_reason')) for x in r],flush=True)
        if session.action_failed:return
    raise RuntimeError('Decision limit')
def review(observe):
    o=observe(['table_cam_front','table_cam_left']); write_json(CHANNEL/'review_observation.json',o); print('WAITING REVIEW',flush=True)
    d=receive(CHANNEL/'review.json')
    return VisualReview(d['verdict'],tuple(c['rgb'] for c in o['cameras'].values()),'self_reviewed')
def main():
    p=argparse.ArgumentParser();p.add_argument('phase',choices=['calibrate','development']);p.add_argument('layout',nargs='?',default='dev_0');args=p.parse_args()
    start=time.time();a=TransferAdapter();arm=AutoBioV2Controller(a,TOOL,gripper=a)
    try:
        if args.phase=='calibrate':
            a.reset('cal_0',RESULTS/'calibration_images');a.deadline=30
            cert=calibrate(QUAL.parent,arm,a,IDENTITY,translation_world_m=[0,0,.01],rotation_vector_world_rad=[0,0,.05],speed_m_s=.05,angular_speed_rad_s=.3,position_tolerance_m=.005,orientation_tolerance_rad=.03,gripper=True)
            write_json(QUAL.parent/'wall.json',dict(start_epoch=start,end_epoch=time.time())); print(cert);return
        CHANNEL.mkdir(parents=True,exist_ok=False)
        if not RUN.exists():
            spec=ExperimentSpec(development_layouts=('dev_0','dev_1','dev_2'),test_layouts=('test_200','test_201','test_202'),original_deadline_s=15,development_budget_s=15,required_verdict='tube_seated_released_withdrawn_stable',max_grasp_attempts=2,require_gripper=True,test_review_source='self_reviewed',condition=dict(task='Transfer centrifuge tube',model='conversation default; exact id unmeasured',prompt_revision='transfer_prompt.md',evaluator_revision='unmodified AutoBio Insert.check',case_reference=dict(mode='frozen_reference',success_weight=.9,failure_weight=.1,shortage='No comparable transfer case initially'),allowed_control_modules=['move_tcp_pose','move_relative','rotate_relative','hold','open_gripper','close_gripper','set_gripper_opening'],online_parameter_rules='Current inspected RGB-D and public instruction; rack CAD pitch .036; speed<=.25 angular<=1.5; offsets<=.015m'))
            files=[str(x.relative_to(ROOT)) for x in (ROOT/'robot_base').glob('*.py')]+['platform_adapter/autobio.py','platform_adapter/autobio_v2.py','platform_adapter/autobio_transfer.py','tasks/transfer_console.py','tasks/transfer_prompt.md','tasks/transfer_assets.json']
            exp=Experiment.create(RUN,ROOT,spec,source_files=files,qualification=QUAL)
        else: exp=Experiment(RUN,ROOT)
        # Instruction is public task text, no target pose is exposed.
        old_reset=a.reset
        def reset(layout,directory):
            old_reset(layout,directory);write_json(CHANNEL/'instruction.json',dict(instruction=a.instruction()))
        a.reset=reset
        e=exp.run('development',args.layout,arm=arm,platform=a,identity=IDENTITY,policy=policy,review=review)
        write_json(RUN/'summary.json',exp.summary());write_json(CHANNEL/'episode_result.json',e); print(e.get('score'),flush=True)
        CHANNEL.rename(a.directory/'decisions')
    finally:a.close()
if __name__=='__main__':main()
