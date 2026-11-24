"""Measured gripper completion with Cartesian hold; original AutoBio is read-only."""
from collections import deque

import numpy as np

from robot_base.adapter import CartesianCommand, MotionLimitError
from .autobio import AutoBioAdapter, AutoBioController


class AutoBioV2Adapter(AutoBioAdapter):
    def reset(self, layout_id, episode_directory):
        super().reset(layout_id, episode_directory)
        # Development uses exactly the original deadline as well.
        self.deadline = float(self.task.time_limit)

    def set_gripper_opening(self, opening, *, remaining_sim_s=None):
        start = self.sim_time_s()
        super().set_gripper_opening(opening, remaining_sim_s=remaining_sim_s)
        current = self.read_state().gripper_opening[0]
        self.last_gripper_completion = dict(
            requested_opening=opening, measured_opening=current,
            target_reached=abs(current - opening) <= .025,
            completion='original_joint_hold_fixed_settle',
            elapsed_sim_s=self.sim_time_s() - start)


class AutoBioV2Controller(AutoBioController):
    def _set_gripper(self, *, closed, remaining_sim_s=None):
        result = super()._set_gripper(closed=closed, remaining_sim_s=remaining_sim_s)
        result.update(self.adapter.last_gripper_completion or {})
        return result

    def set_gripper_opening(self, opening):
        result = super().set_gripper_opening(opening)
        result.update(self.adapter.last_gripper_completion or {})
        return result
