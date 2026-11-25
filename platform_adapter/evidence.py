"""Translate Pipette bridge evidence to the Base episode record."""

import json

from robot_base.evaluation import score_episode
from robot_base.io import sha256, write_json


ACTIONS = {
    'move_tcp_pose', 'move_relative', 'move_continuous', 'rotate_tool',
    'push_relative', 'force_push', 'open_gripper', 'close_gripper', 'hold',
}


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def required_verdict(task):
    return 'released_and_stable' if task.startswith('place_') else 'task_complete'


def archive_episode(folder, task, deadline):
    trace_file = folder / 'trace.jsonl'
    native_file = folder / 'private/evaluation.json'
    review_file = folder / 'final_review.json'
    trace = [json.loads(line) for line in trace_file.read_text(encoding='utf-8').splitlines()]
    native = read_json(native_file)
    review = read_json(review_file) if review_file.is_file() else {}
    if (not trace or trace[-1]['op'] != 'finish' or 'result' not in trace[-1]
            or not any(row['op'] == 'start_evaluation' and 'result' in row for row in trace)):
        raise ValueError('Pipette evaluation start or final evaluator response is missing from the trace')
    if trace[-1]['result'].get('success') is not native['success']:
        raise ValueError('Pipette trace and native evaluator disagree')
    events_file = folder / 'events.jsonl'
    last_observation = None
    with events_file.open('w', encoding='utf-8') as stream:
        for row in trace:
            op = row['op']
            result = row.get('result', {})
            event = {'event': op}
            if op in ACTIONS:
                success = 'result' in row and 'error' not in row
                event.update(event='action', action=op, success=success,
                             status='completed' if success else 'failed')
                last_observation = None
            elif op == 'observe' and 'result' in row:
                last_observation = result
            stream.write(json.dumps({**row, **event}, allow_nan=False) + '\n')

    hashes = {}
    if last_observation and review.get('measurement_id') == last_observation['measurement_id']:
        for view, proof in review.get('image_evidence', {}).items():
            if proof['path'] != last_observation['cameras'].get(view, {}).get('rgb'):
                continue
            path = (folder / proof['path']).resolve()
            if path.is_relative_to(folder) and path.is_file() and sha256(path) == proof['sha256']:
                hashes[path.relative_to(folder).as_posix()] = proof['sha256']

    completed_action = any(row['op'] in ACTIONS and 'result' in row for row in trace)
    action_error = (native['action_error'] or (folder / 'controller_error.json').exists()
                    or any('error' in row for row in trace) or (native['success'] and not completed_action))
    elapsed = native['elapsed_sim_s']
    if type(elapsed) not in (int, float):
        raise ValueError('Pipette elapsed_sim_s must be numeric')
    score = score_episode(evaluator_passed=native['success'] is True, action_error=action_error,
                          elapsed_sim_s=elapsed, original_deadline_s=deadline,
                          visual_verdict=review.get('verdict'), required_verdict=required_verdict(task),
                          visual_evidence=list(hashes), review_source='self_reviewed')
    data = dict(status='completed', elapsed_sim_s=elapsed, score=score,
                evaluator={**native, 'passed': native['success'] is True, 'sha256': sha256(native_file)},
                visual_review={'verdict': review.get('verdict'), 'source': 'self_reviewed',
                               'evidence': list(hashes), 'sha256': sha256(review_file) if review else None},
                visual_evidence_sha256=hashes,
                events_sha256=sha256(events_file), trace_sha256=sha256(trace_file))
    if action_error:
        data.update(status='execution_error', failure_category='execution_error', reason='execution_error')
    elif not score['deadline_met']:
        data.update(failure_category='time_limit', reason='original_deadline_exceeded')
    elif not native['success']:
        data.update(failure_category='task_evaluator', reason=native.get('reason'))
    elif not score['visual_passed']:
        data.update(failure_category='visual_review', reason='final_visual_completion_not_verified')
    write_json(folder / 'result.json', {**native, 'native_success': native['success'],
               'success': score['success_within_original_deadline'],
               'reason': data.get('reason', native.get('reason'))})
    return data
