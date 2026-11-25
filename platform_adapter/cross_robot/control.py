"""Image-reviewed execution of the same bounded recipe on all robots."""
import json
from pathlib import Path
import time
import numpy as np
from PIL import Image, ImageDraw
from platform_adapter.cap.client import RobotAPI
from platform_adapter.ablation.io import write_json, sha256
from platform_adapter.modular.perception import point_from_pixel, point_from_region
from platform_adapter.cross_robot.recipes import pickup_commands, PARAMETERS, TASK


def observe(run):
    run = Path(run); api = RobotAPI(run)
    o = api.call('observe', views=['top', 'main'], geometry=True)
    path = run/'controller_state.json'
    state = json.loads(path.read_text()) if path.exists() else {'attempts': [], 'phase': 'ready', 'decisions': 0}
    state.update(observation=o, measurement_id=o['measurement_id'], review_started_epoch=time.time())
    write_json(path, state)
    panel = Image.new('RGB', (1280, 668), 'white'); draw = ImageDraw.Draw(panel)
    for i, view in enumerate(['top', 'main']):
        panel.paste(Image.open(o['cameras'][view]['rgb']), (640*i, 28))
        draw.text((640*i+8, 6), view, fill='black')
        for xy in range(80, 640, 80):
            draw.line((640*i+xy, 28, 640*i+xy, 667), fill=(90,90,90))
            draw.line((640*i, xy+28, 640*i+639, xy+28), fill=(90,90,90))
            draw.text((640*i+xy+2, 30), str(xy), fill='red')
            draw.text((640*i+2, xy+30), str(xy), fill='red')
    panel_path = run/'observations'/o['measurement_id']/'review.png'; panel.save(panel_path)
    return {'panel': str(panel_path), 'robot': o['robot'], 'phase': state['phase']}


def execute(run, stage, reason, target=None, verdict=None):
    run = Path(run); state_path = run/'controller_state.json'
    state = json.loads(state_path.read_text()); o = state['observation']; mid = state['measurement_id']
    if not mid or not reason.strip(): raise ValueError('Current image review and reason required')
    manifest = json.loads((run/'source_manifest.json').read_text())
    if manifest['task'] != TASK: raise ValueError('Single-task feasibility only')
    recipe_hash = sha256(Path(__file__).with_name('recipes.py'))
    expected = manifest['files'].get('platform_adapter/cross_robot/recipes.py')
    if manifest['split'] != 'dev' and recipe_hash != expected:
        raise ValueError('Task recipe changed after launch')
    if manifest.get('motion_policy')=='continuous':
        from platform_adapter.cross_robot.qualification import runtime_sources
        snapshot={k:v for k,v in manifest['files'].items() if k.startswith('platform_adapter/cross_robot/')}
        if runtime_sources()!=snapshot:raise ValueError('Runtime source changed after launch; start a fresh episode')
    decision = {'stage': stage, 'measurement_id': mid, 'visual_reason': reason,
        'review_wall_s': time.time()-state['review_started_epoch'], 'recipe_sha256': recipe_hash,
        'image_evidence': {k: {'path': c['rgb'], 'sha256': sha256(c['rgb'])} for k,c in o['cameras'].items()},
        'commands': [], 'executed': []}
    api = RobotAPI(run)
    if stage in {'pickup', 'retry'}:
        retry = stage == 'retry'
        if state['phase'] != ('needs_relocalization' if retry else 'ready'):
            raise ValueError('Assess the prior grasp before retrying')
        if len(state['attempts']) >= PARAMETERS['max_attempts']: raise ValueError('Attempt limit reached')
        if not target: raise ValueError('Current image pixel/region required')
        if 'box' in target:
            measured = point_from_region(o, target['view'], target['pixel'], target['box'])
        else:
            measured = point_from_pixel(o, target['view'], target['pixel'])
        decision['measurement'] = measured
        commands = pickup_commands(measured['point_world_m'], o['robot']['tcp_position_world_m'], retry)
        state['attempts'].append({'measurement_id': mid, 'target': measured, 'retry': retry})
        state['phase'] = 'pending_verification'
    elif stage == 'assess':
        if state['phase'] != 'pending_verification' or verdict not in {'held', 'empty', 'lost', 'uncertain'}:
            raise ValueError('Explicit visual grasp assessment required')
        decision['verdict'] = verdict; state['attempts'][-1]['verdict'] = verdict
        if verdict == 'held':
            state['phase'] = 'holding'; commands = []
        elif verdict in {'empty', 'lost'} and len(state['attempts']) < PARAMETERS['max_attempts']:
            state['phase'] = 'needs_relocalization'
            commands = [{'op': 'translate', 'delta': [0, 0, .06], 'speed': .15}, {'op': 'ensure_open'}]
        else:
            state['phase'] = 'stopped'; commands = []
    elif stage == 'finish': commands = [{'op': 'finish'}]; state['phase'] = 'finished'
    else: raise ValueError('Unsupported task stage')
    decision['commands'] = commands
    output = run/'decisions'/f"decision_{state['decisions']:04}.json"
    state['decisions'] += 1; state['measurement_id'] = None
    write_json(state_path, state); write_json(output, decision)
    try:
        motion_context='visually_held' if state['phase']=='holding' else 'empty'
        if stage=='assess' and verdict in {'empty','lost'}:motion_context='unknown'
        for c in commands:
            op = c['op']
            if op == 'ensure_open':
                current = api.call('state')
                result = {'already_open': True} if current['gripper']['is_open'] else api.call('open_gripper', measurement_id=mid)
            elif op in {'pose', 'translate'}:
                current = api.call('state')
                position = c['position'] if op == 'pose' else (np.asarray(current['tcp_position_world_m'])+c['delta']).tolist()
                result = api.call('move_tcp_pose', measurement_id=mid, position_world_m=position,
                    quaternion_wxyz=c.get('quaternion', current['tcp_quaternion_wxyz']), speed_m_s=c['speed'],
                    motion_context=motion_context)
            elif op == 'close':
                result = api.call('close_gripper', measurement_id=mid)
                motion_context='contact_possible'
            elif op == 'hold': result = api.call('hold', measurement_id=mid, seconds=c['seconds'])
            elif op == 'finish': result = api.finish()
            else: raise ValueError('Unknown recipe command')
            decision['executed'].append({'command': c, 'result': result})
            if op in {'pose','close'}:
                # Preserve intermediate contact evidence without changing the
                # fixed recipe or using object truth to choose a new action.
                diagnostic_observation=api.call('observe',views=['top','main'],geometry=True)
                decision['executed'][-1]['after_action_observation']=diagnostic_observation['measurement_id']
    except Exception as exc:
        decision['execution_error'] = str(exc); state['phase'] = 'stopped'
        write_json(run/'controller_error.json', {'error': str(exc), 'measurement_id': mid})
    write_json(output, decision); write_json(state_path, state)
    if stage == 'finish': return decision
    result = observe(run); result['execution_error'] = decision.get('execution_error')
    return result
