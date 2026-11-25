"""First code policy. Frozen before collecting development failure evidence."""
import json
import os
from pathlib import Path
import numpy as np
from cap.client import RobotAPI
from cap.geometry import rotation
from cap.vision import locate


def translate(api, target, measurement_id, speed=.25):
    target = np.asarray(target, float)
    while True:
        observation = api.observe()
        current = np.array(observation['robot']['hand_position_world_m'])
        delta = target - current
        distance = np.linalg.norm(delta)
        if distance < .004:
            return observation
        delta *= min(1., .095 / distance)
        api.move_relative(delta.tolist(), measurement_id, speed)


def orient_down(api, observation):
    # Shortest axis-angle from the current hand to a fixed downward grasp.
    import cv2
    desired = np.diag([1., -1., -1.])
    current = rotation(observation['robot']['hand_quat_wxyz'])
    vector = cv2.Rodrigues(desired @ current.T)[0].reshape(3)
    n = max(1, int(np.ceil(np.linalg.norm(vector) / .34)))
    for _ in range(n):
        api.rotate_tool((vector/n).tolist(), observation['measurement_id'])


def run(api):
    obs = api.observe()
    measurement = locate(obs)
    print(json.dumps({'visual_measurement': measurement}), flush=True)
    evidence = Path(os.environ['CAP_EXCHANGE']) / 'policy_measurement.json'
    evidence.write_text(json.dumps(measurement, indent=2))
    mid = measurement['measurement_id']
    api.open_gripper(mid)
    orient_down(api, obs)
    point = np.array(measurement['point_world_m'])
    # panda_hand -> finger grasp centre: +0.1034m local Z (down in this pose).
    grasp = point + [0, 0, .1034 - .025]
    approach = grasp + [0, 0, .08]
    translate(api, approach, mid)
    translate(api, grasp, mid, .12)
    api.close_gripper(mid)
    translate(api, grasp + [0, 0, .07], mid, .15)
    api.hold(.6, mid)


if __name__ == '__main__':
    api = RobotAPI()
    try:
        run(api)
    finally:
        print(json.dumps({'evaluation': api.finish()}), flush=True)
