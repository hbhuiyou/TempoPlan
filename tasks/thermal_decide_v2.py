"""Frozen parameter calculator. The model selects stages AFTER viewing images.

Only public observation files, Base perception and public CAD are read here.
This does not select a stage or infer task success autonomously.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from robot_base.geometry import rotation, quaternion
from robot_base.perception import point_from_pixel
from tasks.thermal_geometry import lever

CHANNEL = Path(__file__).resolve().parents[1] / 'results/thermal_open_v2/channel'


def build(args, obs):
    if args.stage == 'start':
        grounding = point_from_pixel(obs, 'table_cam_front', args.pixel, radius=0)
        # Visual front surface to public collision handle-center offset.
        anchor = (np.asarray(grounding['point_world_m']) - [.009, .00135, .0013]
                  - lever(-1.9, -.94)[0])
        (CHANNEL / 'grounding.json').write_text(json.dumps(
            dict(grounding=grounding, anchor=anchor.tolist()), indent=2))
    else:
        anchor = np.asarray(json.loads((CHANNEL / 'grounding.json').read_text())['anchor'])
    offset = np.asarray(args.offset)

    def pose(lid, latch, frame=1, clearance=0):
        p, q = lever(lid, latch)
        r = rotation(q)
        if frame == 1:
            r = r @ Rotation.from_euler('x', 90, degrees=True).as_matrix()
        local = [0, clearance, 0] if frame == 1 else [0, 0, -clearance]
        return p + anchor + offset + r @ local, r

    def move(lid, latch, frame=1, clearance=0, speed=None, context='contact_possible'):
        p, r = pose(lid, latch, frame, clearance)
        return dict(name='move_tcp_pose', parameters=dict(
            position_world_m=p.tolist(), quaternion_wxyz=quaternion(r),
            speed_m_s=speed or args.speed, angular_speed_rad_s=args.angular,
            motion_context=context))

    partial = dict(name='set_gripper_opening', parameters=dict(opening=args.aperture))
    close = dict(name='close_gripper', parameters={})
    opening = dict(name='open_gripper', parameters={})
    hold = dict(name='hold', parameters=dict(seconds=args.hold))
    if args.stage == 'start':
        actions = [move(-1.9, -.94, 2, .04, context='empty'), partial,
                   move(-1.9, -.94, 2, speed=args.grip_speed), close,
                   move(-1.9, args.first_latch, 2)]
    elif args.stage == 'unlock':
        actions = [move(-1.9, h, 2, context='visually_held') for h in (args.angles or [-.32, 0])]
        actions += [partial, move(-1.9, 0, 2, .04)]
    elif args.stage == 'grasp_lid':
        actions = [move(-1.9, 0, args.frame, .04),
                   move(-1.9, 0, args.frame, speed=args.grip_speed), close,
                   move(args.first_lid, 0, args.frame)]
    elif args.stage == 'lift_lid':
        actions = [move(l, 0, args.frame, context='visually_held')
                   for l in (args.angles or [-1.4, -1.1, -.8, -.5, -.2, 0])]
    elif args.stage == 'correct':
        actions = [partial, move(0, 0, 1, .05),
                   move(0, args.grasp_latch, args.frame, .04),
                   move(0, args.grasp_latch, args.frame, speed=args.grip_speed), close,
                   move(0, args.first_latch, args.frame)]
    elif args.stage == 'finish_latch':
        actions = [move(0, h, args.frame, context='visually_held')
                   for h in (args.angles or [-.32, 0])]
        actions += [partial, move(0, 0, args.frame, .05), opening, hold]
    elif args.stage == 'release':
        actions = [partial, move(0, 0, args.frame, .05), opening, hold]
    else:
        raise ValueError(args.stage)
    return dict(measurement_id=obs['measurement_id'], reason=args.reason,
                viewed_images=[obs['cameras'][v]['rgb'] for v in args.views],
                actions=actions, stage=args.stage,
                public_grounding=json.loads((CHANNEL / 'grounding.json').read_text()),
                reference_mode='frozen_reference',
                memory_scope='current_agent_current_experiment',
                decision_priority='success_experience_first')


def main():
    global CHANNEL
    parser = argparse.ArgumentParser()
    parser.add_argument('index', type=int)
    parser.add_argument('stage', choices=['start', 'unlock', 'grasp_lid', 'lift_lid',
                                          'correct', 'finish_latch', 'release'])
    parser.add_argument('--reason', required=True)
    parser.add_argument('--views', nargs='+', default=['table_cam_left'])
    parser.add_argument('--pixel', nargs=2, type=float)
    parser.add_argument('--directory', type=Path, default=CHANNEL.parent)
    parser.add_argument('--offset', nargs=3, type=float, default=[0, 0, 0])
    parser.add_argument('--speed', type=float, default=.2)
    parser.add_argument('--angular', type=float, default=1.4)
    parser.add_argument('--grip-speed', type=float, default=.08)
    parser.add_argument('--frame', type=int, choices=[1, 2], default=1)
    parser.add_argument('--first-latch', type=float, default=-.64)
    parser.add_argument('--grasp-latch', type=float, default=-.94)
    parser.add_argument('--first-lid', type=float, default=-1.65)
    parser.add_argument('--aperture', type=float, default=7 / 24)
    parser.add_argument('--hold', type=float, default=.5)
    parser.add_argument('--angles', nargs='+', type=float)
    args = parser.parse_args()
    CHANNEL = args.directory.resolve() / 'channel'
    if args.stage == 'start' and args.pixel is None:
        parser.error('start requires --pixel from the current reviewed image')
    if not (.01 <= args.speed <= .25 and .1 <= args.angular <= 1.5
            and .01 <= args.grip_speed <= .25 and np.max(np.abs(args.offset)) <= .015):
        raise ValueError('Parameters outside declared online ranges')
    obs = json.loads((CHANNEL / f'observation_{args.index:03d}.json').read_text())
    destination = CHANNEL / f'decision_{args.index:03d}.json'
    if destination.exists():
        raise FileExistsError(destination)
    command = build(args, obs)
    destination.write_text(json.dumps(command, indent=2))
    print('submitted', args.stage, 'actions', len(command['actions']), 'observation', obs['measurement_id'])


if __name__ == '__main__':
    main()
