"""Transfer scene bridge; original AutoBio task, physics and evaluator retained."""
import os, sys
from pathlib import Path
import numpy as np
import mujoco
from .autobio import AUTOBIO, AutoBioAdapter
from .autobio_v2 import AutoBioV2Adapter, AutoBioV2Controller

class TransferAdapter(AutoBioV2Adapter):
    def __init__(self):
        # AutoBio loads its native plugin relative to cwd at import time.
        previous = Path.cwd()
        sys.path.insert(0, str(AUTOBIO))
        try:
            os.chdir(AUTOBIO)
            from task import create_task
            self.task = create_task('insert')
        finally:
            os.chdir(previous)
        self.model, self.data = self.task.model, self.task.data
        self.arm = self.task.arm
        self.arm.gripper_jnt_adr = self.model.joint('/ur:2f85:right_driver_joint').qposadr.item()
        self.dt = .01
        self.substeps = round(self.dt / self.task.dt)
        self.joints = np.arange(self.arm.jnt_adr, self.arm.jnt_adr + 6)
        self.dofs = self.model.jnt_dofadr[[self.model.joint('/ur:' + n).id for n in
            ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3')]]
        self.renderer = mujoco.Renderer(self.model, 480, 640)
        self.directory = None
        self.frame = 0
        self.deadline = None


    def reset(self, layout_id, episode_directory):
        AutoBioAdapter.reset(self, layout_id, episode_directory)
        self.deadline = self.task.time_limit

    def evaluate(self):
        passed = bool(self.task.check())
        return dict(passed=passed, reason='original Insert.check passed' if passed else 'tube outside original target slot or seating height tolerance', sim_time_s=self.sim_time_s())

    def instruction(self):
        return self.task.task_info['prefix']
