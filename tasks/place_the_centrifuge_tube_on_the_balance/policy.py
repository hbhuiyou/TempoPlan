"""Reusable pickup and transfer from the tube-on-balance strategy."""

from platform_adapter.modular.programs import anchor, step


def pickup_steps(cap_pixel, pan_pixel, *, pan_radius=1, contact_offset_m=(0, 0, -.005)):
    return [
        step('ground', label='tube_cap', view='main', pixel=list(cap_pixel), radius=1),
        step('ground', label='pan_center', view='top', pixel=list(pan_pixel), radius=pan_radius),
        step('grasp', point_world_m=anchor('tube_cap', contact_offset_m), clearance_m=.06,
             descent_speed=.18, continuous=True),
        step('lift', height_m=.20, speed=.25, continuous=True),
    ]


def placement_steps(pan_world_m, *, hand_above_pan_m=.2734, tolerance_m=.012):
    """Use after visual retention is confirmed. Review released stability after retreat."""
    x, y, z = pan_world_m
    return [
        step('move_to', position_world_m=[x, y, z + hand_above_pan_m], speed=.25,
             tolerance=tolerance_m, continuous=True),
        step('gripper', closed=False),
        step('move_continuous', delta_m=[-.12, 0, .03], speed=.25),
        step('hold', seconds=1),
    ]
