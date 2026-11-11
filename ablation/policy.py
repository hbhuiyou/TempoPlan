"""One motion program, four selectable perception conditions; no online LLM."""
import json
import os
from pathlib import Path
import numpy as np
from cap.client import RobotAPI
from cap.vision import locate as legacy_locate
from ablation.perception import locate

VIEWS = {'legacy_top': ['top'], 'top': ['top'], 'main': ['main'], 'top_main': ['top', 'main']}


class ViewAPI(RobotAPI):
    def __init__(self, mode):
        super().__init__()
        self.views = VIEWS[mode]

    def observe(self):
        observation = super().observe()
        return {**observation, 'cameras': {name: observation['cameras'][name] for name in self.views}}


def translate(api, target, mid, speed=.25):
    target = np.asarray(target, float)
    for _ in range(20):
        obs = api.observe()
        delta = target - np.array(obs['robot']['hand_position_world_m'])
        distance = np.linalg.norm(delta)
        if distance < .008:
            return obs
        api.move_relative((delta*min(1., .095/distance)).tolist(), mid, speed)
    raise RuntimeError('Cartesian target did not converge')


def run(api, mode):
    obs = api.observe()
    try:
        if mode == 'legacy_top':
            m = {**legacy_locate(obs), 'mode': mode, 'cameras_used': ['top']}
        else:
            m = locate(obs, mode)
    except Exception as exc:
        failure = {'mode': mode, 'cameras_used': VIEWS[mode], 'measurement_id': obs['measurement_id'],
                   'error': f'{type(exc).__name__}: {exc}'}
        (Path(os.environ['CAP_EXCHANGE']) / 'perception_error.json').write_text(json.dumps(failure, indent=2))
        raise
    print(json.dumps({'visual_measurement': m}), flush=True)
    (Path(os.environ['CAP_EXCHANGE']) / 'policy_measurement.json').write_text(json.dumps(m, indent=2))
    mid = m['measurement_id']
    rim = np.array(m['rim_point_world_m'])
    tilt = .5
    grasp = rim - .1034*np.array([np.sin(tilt), 0., -np.cos(tilt)]) + [0, 0, -.025]
    approach = grasp + [0, 0, .05]
    if min(obs['robot']['finger_position_m']) < .035:
        api.open_gripper(mid)
    api.rotate_tool([0, -tilt/2, 0], mid)
    api.rotate_tool([0, -tilt/2, 0], mid)
    hand = np.array(api.observe()['robot']['hand_position_world_m'])
    translate(api, [hand[0], hand[1], approach[2]], mid)
    translate(api, approach, mid)
    translate(api, grasp, mid, .12)
    api.close_gripper(mid)
    translate(api, grasp + [0, 0, .05], mid, .25)
    api.hold(.5, mid)
    print(json.dumps({'verification_robot': api.observe()['robot']}), flush=True)


if __name__ == '__main__':
    mode = os.environ['CAP_VIEW_MODE']
    api = ViewAPI(mode)
    try:
        run(api, mode)
    finally:
        print(json.dumps({'evaluation': api.finish()}), flush=True)
