"""Original AutoBio scene and evaluation for screwing on the centrifuge tube cap."""
import numpy as np

from .autobio_dual import AutoBioDualAdapter


class ScrewTightenAdapter(AutoBioDualAdapter):
    def __init__(self, arm_names):
        super().__init__("screw_tighten", arm_names)

    def evaluate(self):
        passed = bool(self.task.check())
        # Evaluator diagnostics are archived after the policy has returned.
        cap = self.task.object.get_cap_pose(self.data).pos
        tube = self.task.object.get_body_pose(self.data).pos
        separation = float(np.linalg.norm(self.task.cap_site_pos[:2] - self.task.tube_site_pos[:2]))
        thread_pair = {self.model.geom("6/nut").id, self.model.geom("7/bolt").id}
        thread_contact = any({contact.geom1, contact.geom2} == thread_pair for contact in self.data.contact)
        return {
            "passed": passed,
            "reason": "original ScrewTighten.check passed" if passed
                      else "original cap height, horizontal alignment or thread contact criterion failed",
            "sim_time_s": self.sim_time_s(),
            "height_difference_m": float(cap[2] - tube[2]),
            "horizontal_alignment_m": separation,
            "thread_contact": thread_contact,
        }
