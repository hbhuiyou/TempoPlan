"""Read-only, robot-independent migration triage. Uses only standard Python.

python3 -m cross_robot.diagnose --run RESULTS_DIR [--compare OLD_DIR] [--output report.json]
Symptoms are evidence for a next test, not a claim of unique physical causality.
"""
import argparse
import json
from pathlib import Path


def read_json(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def diagnose(run):
    run=Path(run)
    if not run.is_dir():raise FileNotFoundError(run)
    result=read_json(run/'result.json',{})
    hardware=read_json(run/'hardware.json',{})
    manifest=read_json(run/'source_manifest.json',{})
    endpoint=read_json(run/'last_motion_failure.json',{})
    path=read_json(run/'path_failure.json',{})
    controller=read_json(run/'controller_error.json',{})
    probe=read_json(run/'joint_consistency_probe.json',{})
    infrastructure=read_json(run/'infrastructure_error.json',{})
    events=[json.loads(x) for x in (run/'trace.jsonl').read_text().splitlines()] if (run/'trace.jsonl').exists() else []
    active=False;closes=0
    for e in events:
        if e.get('op')=='start_evaluation' and 'result' in e:active=True
        if active and e.get('op')=='close_gripper':closes+=1
    decisions=[read_json(p,{}) for p in sorted((run/'decisions').glob('*.json'))]
    verdicts=[d['verdict'] for d in decisions if d.get('stage')=='assess' and 'verdict' in d]
    findings=[]
    def add(code,evidence,next_test):
        findings.append({'code':code,'evidence':evidence,'next_test':next_test})
    if infrastructure:
        add('infrastructure_failure',infrastructure,'Check simulator startup/process and GPU before changing grasp parameters.')
    frames=[endpoint.get('kinematics',{})]+[x.get('kinematics',{}) for x in path.get('samples',[])]
    pinned={};max_lag=0.;rank=[]
    names=hardware.get('arm_joint_names',[])
    for k in frames:
        low,high=k.get('lower_margin_rad',[]),k.get('upper_margin_rad',[])
        for i,(a,b) in enumerate(zip(low,high)):
            margin=min(a,b)
            if margin<=.001:
                name=names[i] if i<len(names) else f'joint_index_{i}'
                pinned[name]=min(margin,pinned.get(name,float('inf')))
        q=k.get('joint_positions_rad',[]);target=k.get('joint_position_targets_rad',[])
        max_lag=max([max_lag]+[abs(a-b) for a,b in zip(q,target)])
        if 'rank_at_1e_minus_4' in k:rank.append(k['rank_at_1e_minus_4'])
    if pinned:
        add('joint_limit_constrained_motion',{'near_limit_joints_rad':pinned,'endpoint_position_error_m':endpoint.get('endpoint_error_m')},
            'Screen the original intermediate pose and final grasp separately with bounded multi-start IK. Try another allowed approach/path; do not infer global unreachability from one search.')
    error=' '.join(str(x.get('error','')) for x in (controller,path,endpoint))
    if 'tracking error' in error or path:
        add('cartesian_tracking_failure',{'error':error.strip(),'last_path_error_m':path.get('samples',[{}])[-1].get('position_error_m') if path.get('samples') else None},
            'Repeat the same empty path at a lower speed or with measured-progress time scaling, preserving error thresholds and recording duration.')
    if 'progress stalled' in error:
        add('feedback_progress_stalled',{'error':error.strip()},
            'Waiting alone did not close the residual. Check actual drive gains, friction, gravity and contacts; validate any bounded drive changes on empty motion before a task.')
    if max_lag>.05:
        add('joint_tracking_lag',{'maximum_target_actual_gap_rad':max_lag,'minimum_observed_jacobian_rank':min(rank) if rank else None},
            'Compare measured joint response at different speeds; inspect gravity, effort saturation, friction and contacts if slowing does not resolve it. Rank alone cannot exclude all singularity or collision issues.')
    model_error=probe.get('serial_model_max_position_error_m')
    if model_error is not None and (model_error>.001 or probe.get('serial_model_max_orientation_error_rad',0)>.01):
        add('kinematic_model_mismatch',{'position_error_m':model_error,'orientation_error_rad':probe.get('serial_model_max_orientation_error_rad')},
            'Check joint ancestor order, units, link/COM Jacobian reference and base/tool frames before planning.')
    if verdicts and verdicts[-1] in {'empty','lost'}:
        add('empty_or_lost_grasp',{'visual_verdict':verdicts[-1],'task_close_commands':closes},
            'Relocalize in a fresh image; inspect TCP/contact-center calibration, grasp depth and actual finger geometry before a bounded retry.')
    if result.get('success') and (not verdicts or verdicts[-1]!='held') and manifest.get('episode_kind')=='task':
        add('visual_confirmation_missing',{'native_success':result.get('original_evaluator_success',result['success']),'visual_verdicts':verdicts},
            'Review after-lift images and explicitly verify the object is held; do not infer grasp from gripper closure alone.')
    if infrastructure:status='infrastructure_failed'
    elif manifest.get('episode_kind') in {'calibration','hardware'} and not active:
        status='calibration_only'
    elif manifest.get('episode_kind')=='task' and not active:
        status='pre_task_failure' if result else 'incomplete'
    elif result.get('success') and result.get('original_evaluator_success',True) and verdicts and verdicts[-1]=='held':status='visually_verified_task_success'
    elif result:status='task_failed'
    else:status='incomplete'
    if status=='task_failed' and not findings:
        add('unresolved_task_failure',{'reason':result.get('reason'),'task_close_commands':closes},
            'Inspect the first unsuccessful action and after-action images; collect motion and gripper evidence before assigning a cause.')
    return {'run':str(run.resolve()),'robot':manifest.get('robot',hardware.get('robot_spec',{}).get('robot_id')),
        'status':status,'episode_kind':manifest.get('episode_kind'),'task_evaluation_started':active,
        'task_sim_s':result.get('elapsed_sim_s'),'formal':result.get('scored',False),
        'task_close_commands':closes,'visual_verdicts':verdicts,'findings':findings,
        'limitations':'Evidence-based triage, not a unique-cause proof or automatic repair. Calibration-only evaluator failures are not task failures. No object ground truth is used.'}


def compare(a,b):
    codes_a={f['code'] for f in a['findings']};codes_b={f['code'] for f in b['findings']}
    return {'shared_symptom_codes':sorted(codes_a&codes_b),'reference_only_codes':sorted(codes_b-codes_a),
        'current_only_codes':sorted(codes_a-codes_b),'reference_status':b['status'],
        'interpretation':'Shared symptoms suggest similar next tests; they do not prove identical root causes.'}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',required=True);p.add_argument('--compare');p.add_argument('--output')
    args=p.parse_args();report=diagnose(args.run)
    if args.compare:report['comparison']=compare(report,diagnose(args.compare))
    text=json.dumps(report,ensure_ascii=False,indent=2)+'\n'
    if args.output:
        out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(text)
    print(text,end='')


if __name__=='__main__':main()
