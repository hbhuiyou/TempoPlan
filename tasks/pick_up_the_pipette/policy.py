"""Reusable stages from the demonstrated grip-and-transfer strategy."""

from platform_adapter.modular.programs import anchor, step


def pickup_steps(pickup_pixel, *, retry=False, contact_offset_m=None):
    """Anchor the grasp to the exposed grip measured in the current top image."""
    label = 'object_retry' if retry else 'object'
    if contact_offset_m is None:
        contact_offset_m = (0, 0, -.035) if retry else (-.025, 0, -.035)
    steps = [step('ground', label=label, view='top', pixel=list(pickup_pixel), radius=1)]
    if not retry:
        steps.append(step('rotate', rotation_vector_rad=[0, -.7, 0]))
    return steps + [
        step('grasp', point_world_m=anchor(label, contact_offset_m), clearance_m=.01, continuous=True),
        step('lift', height_m=.02, continuous=True),
        step('move_continuous', delta_m=[-.05, 0, .01], speed=.20),
    ]


def transfer_step(hand_world_m, dish_world_m, *, fraction=1., staging_offset_m=-.06):
    """Move toward the current dish estimate at hand height, then review retention."""
    target = [dish_world_m[0] + staging_offset_m, dish_world_m[1], hand_world_m[2]]
    position = [hand + fraction * (goal - hand) for hand, goal in zip(hand_world_m, target)]
    return step('move_to', position_world_m=position, speed=.25)
