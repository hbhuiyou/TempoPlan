"""Development revision: reserve a full 0.5s stationary hold in the 7s limit.

Uses the same RGB/depth detector as v2, with a 0.5-rad tool tilt towards the
tube. The calibrated hand-to-grasp offset is rotated with the tool, keeping
the wrist closer to the robot while the fingers reach the measured tube rim.
"""
import json
import os
from pathlib import Path
import numpy as np
from cap.client import RobotAPI
from cap.vision import locate


def translate(api, target, measurement_id, speed=.25):
    target = np.asarray(target, float)
    for _ in range(20):
        obs = api.observe()
        delta = target - np.array(obs['robot']['hand_position_world_m'])
        distance = np.linalg.norm(delta)
        if distance < .008:
            return obs
        delta *= min(1., .095/distance)
        api.move_relative(delta.tolist(), measurement_id, speed)
    raise RuntimeError('Cartesian target did not converge')


def run(api):
    obs = api.observe()
    m = locate(obs)
    mid = m['measurement_id']
    print(json.dumps({'visual_measurement': m}), flush=True)
    (Path(os.environ['CAP_EXCHANGE']) / 'policy_measurement.json').write_text(json.dumps(m, indent=2))
    rim = np.array(m['rim_point_world_m'])
    tilt = .5
    tool_z = np.array([np.sin(tilt), 0., -np.cos(tilt)])
    grasp = rim - .1034*tool_z + [0, 0, -.025]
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
    api = RobotAPI()
    try:
        run(api)
    finally:
        print(json.dumps({'evaluation': api.finish()}), flush=True)
