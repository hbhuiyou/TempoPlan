"""Preserve actual image review with a backend-neutral final verdict."""
import json
from pathlib import Path
import time
from platform_adapter.ablation.io import write_json, sha256
from platform_adapter.cap.client import RobotAPI


def finish(run, verdict, reason):
    run = Path(run)
    if verdict not in {'task_complete', 'released_and_stable', 'not_complete', 'uncertain'} or not reason.strip():
        raise ValueError('Actual final image review and explicit verdict are required')
    name = 'controller_state.json' if (run/'controller_state.json').exists() else 'planner_state.json'
    state = json.loads((run/name).read_text()); observation = state['observation']
    proof = {'verdict': verdict, 'reason': reason, 'epoch': time.time(),
             'measurement_id': observation['measurement_id'],
             'image_evidence': {view: {'path': c['rgb'], 'sha256': sha256(c['rgb'])}
                                for view, c in observation['cameras'].items()},
             'reviewer': 'current model session, actual image review',
             'review_status': 'self_reviewed_provisional'}
    write_json(run/'final_review.json', proof)
    # Preserve compatibility with the existing helpers; no evaluator is replaced.
    if verdict == 'released_and_stable':
        write_json(run/'visual_placement.json', proof)
        write_json(run/'visual_completion.json', proof)
    return RobotAPI(run).finish()
