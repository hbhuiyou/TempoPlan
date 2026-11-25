"""Pipette tasks with completed experimental batches, in seed-stream order."""

from . import (
    close_the_centrifuge_lid,
    pick_up_the_pipette,
    pick_up_the_tube,
    place_the_centrifuge_tube_on_the_balance,
    take_out_the_petri_dish,
)


TASKS = (
    pick_up_the_tube.TASK,
    pick_up_the_pipette.TASK,
    close_the_centrifuge_lid.TASK,
    take_out_the_petri_dish.TASK,
    place_the_centrifuge_tube_on_the_balance.TASK,
)
