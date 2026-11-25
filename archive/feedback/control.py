"""Actual current-session image review; no synthetic/model-replayed decisions."""
import argparse
import json
import math
import time
import numpy as np
from PIL import Image, ImageDraw
from cap.client import RobotAPI
from cap.equipment import ROOT
from cap.geometry import vector3
from ablation.perception import locate
from ablation.io import write_json, sha256
from ablation.run import inside
from feedback.bridge import allowed_views


def observe(run, geometry=False):
    run = inside(run)
    config = json.loads((run/'condition.json').read_text())
    state_file = run/'model_state.json'
    state = json.loads(state_file.read_text()) if state_file.exists() else {'decisions': 0, 'gripper_closed': False}
    observation = RobotAPI(run).call('observe', geometry=geometry)
    state.update(observation)
    state['mode'] = config['mode']
    state['views'] = list(observation['cameras'])
    if geometry:
        measurement = locate({**observation, 'cameras': {'top':observation['cameras']['top']}}, 'top')
        rim = np.array(measurement['rim_point_world_m'])
        grasp = rim-.1034*np.array([math.sin(.5), 0, -math.cos(.5)])+[0, 0, -.025]
        state['coarse_approach_world_m'] = (grasp+[0, 0, .05]).tolist()
        write_json(run/'coarse_measurement.json', measurement)
    state['review_started_monotonic'] = time.monotonic()
    write_json(state_file, state)
    panel = Image.new('RGB', (640*len(state['views']), 668), 'white')
    draw = ImageDraw.Draw(panel)
    for i, key in enumerate(state['views']):
        panel.paste(Image.open(observation['cameras'][key]['rgb']), (640*i, 28))
        draw.text((640*i+10, 7), key, fill='black')
    path = run/'observations'/state['measurement_id']/'review.png'
    panel.save(path)
    packet = {k:state[k] for k in ['measurement_id', 'phase', 'coarse_done', 'wrist_enabled', 'robot']}
    packet['views'] = state['views']
    packet['panel'] = str(path)
    if geometry:
        packet['coarse_approach_world_m'] = state['coarse_approach_world_m']
    write_json(path.parent/'model_packet.json', packet)
    return packet


def validate(state, decision):
    if not state.get('measurement_id') or decision.get('measurement_id') != state['measurement_id']:
        raise ValueError('Must reference a fresh actual observation')
    if decision.get('inspected_views') != state['views']:
        raise ValueError('Review all supplied condition images')
    if state['views'] != allowed_views(state['mode'], state['wrist_enabled']):
        raise ValueError('Camera schedule mismatch')
    if not str(decision.get('visual_reason', '')).strip():
        raise ValueError('Actual visual reason required')
    action = decision['action']
    if action not in {'coarse_approach', 'enable_wrist', 'move', 'close', 'lift', 'hold', 'finish'}:
        raise ValueError('Unknown decision')
    if state['decisions'] >= 18 and action != 'finish':
        raise ValueError('18-decision limit; finish this episode')
    if action == 'coarse_approach' and state['coarse_done']:
        raise ValueError('Coarse helper runs once')
    if action in {'move', 'close', 'lift', 'hold', 'enable_wrist'} and not state['coarse_done']:
        raise ValueError('Complete coarse approach first')
    if action == 'enable_wrist' and (state['mode'] != 'adaptive' or state['wrist_enabled']):
        raise ValueError('Invalid wrist handoff')
    if action == 'move':
        delta = vector3(decision['xyz_m'], .02)
        if np.linalg.norm(delta[:2]) > .006+1e-9:
            raise ValueError('At most 6 mm lateral motion per reviewed image')
    if action == 'close' and state['gripper_closed']:
        raise ValueError('No grasp retries')
    if action in {'lift', 'hold'} and not state['gripper_closed']:
        raise ValueError('Close before lift or hold')


def decide(run, decision):
    run = inside(run)
    state_file = run/'model_state.json'
    state = json.loads(state_file.read_text())
    validate(state, decision)
    api = RobotAPI(run)
    mid = state['measurement_id']
    record = {**decision, 'origin': 'current Codex session, direct inspection of current review panel',
              'review_wall_seconds': time.monotonic()-state['review_started_monotonic'],
              'elapsed_sim_s_before': state['robot']['elapsed_sim_s'],
              'image_evidence': {k:{'path':v['rgb'], 'sha256':sha256(v['rgb'])} for k,v in state['cameras'].items()}}
    file = run/'model_decisions'/f"decision_{state['decisions']:04}.json"
    state['decisions'] += 1
    state['measurement_id'] = None
    write_json(state_file, state)
    write_json(file, record)
    try:
        action = decision['action']
        if action == 'coarse_approach':
            target = np.array(state['coarse_approach_world_m'])
            if min(state['robot']['finger_position_m']) < .035:
                api.open_gripper(mid)
            api.rotate_tool([0, -.25, 0], mid)
            api.rotate_tool([0, -.25, 0], mid)
            def translate(target):
                for _ in range(20):
                    robot = api.call('observe', internal=True)['robot']
                    delta = np.array(target)-robot['hand_position_world_m']
                    distance = np.linalg.norm(delta)
                    if distance < .008:
                        return
                    api.move_relative((delta*min(1., .095/distance)).tolist(), mid, .25)
                raise RuntimeError('Coarse helper failed to converge')
            hand = api.call('observe', internal=True)['robot']['hand_position_world_m']
            translate([hand[0], hand[1], target[2]])
            translate(target)
            result = api.call('coarse_complete', measurement_id=mid)
        elif action == 'enable_wrist':
            result = api.call('enable_wrist', measurement_id=mid, visual_reason=decision['visual_reason'])
        elif action == 'move':
            result = api.move_relative(decision['xyz_m'], mid, .12)
        elif action == 'close':
            result = api.close_gripper(mid)
            state['gripper_closed'] = True
        elif action == 'lift':
            result = api.move_relative([0, 0, .05], mid, .25)
        elif action == 'hold':
            result = api.hold(.5, mid)
        else:
            result = api.finish()
        record['execution_result'] = result
    except Exception as exc:
        record['execution_error'] = str(exc)
    write_json(file, record)
    write_json(state_file, state)
    if decision['action'] == 'finish':
        return record
    packet = observe(run)
    packet['last_execution'] = record.get('execution_result', record.get('execution_error'))
    return packet


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True)
    parser.add_argument('--decision', help='Structured decision supplied by the current model after image inspection')
    args = parser.parse_args()
    if args.decision:
        result = decide(args.run, json.loads(args.decision))
    else:
        result = observe(args.run, geometry=True)
    print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
