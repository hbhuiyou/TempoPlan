"""Opt-in checks against the real, unmodified AutoBio installation."""
import os
from pathlib import Path
import tempfile
import unittest

import numpy as np


@unittest.skipUnless(os.environ.get('RUN_AUTOBIO') == '1', 'set RUN_AUTOBIO=1 with AutoBio environment')
class AutoBioIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from platform_adapter.autobio import AutoBioAdapter
        cls.adapter = AutoBioAdapter()
        cls.temporary = tempfile.TemporaryDirectory()

    @classmethod
    def tearDownClass(cls):
        cls.adapter.close()
        cls.temporary.cleanup()

    def setUp(self):
        self.adapter.reset('probe_0', Path(self.temporary.name) / self.id().split('.')[-1])

    def test_synchronized_rgbd_and_camera_transform(self):
        from robot_base.geometry import deproject, rotation
        a = self.adapter
        before = a.sim_time_s()
        frames = a.capture(a.camera_views)
        self.assertEqual(before, a.sim_time_s())
        for frame in frames.values():
            self.assertTrue(Path(frame['rgb']).is_file())
            depth = np.load(frame['depth_m'])
            self.assertEqual(depth.shape, (480, 640))
            uv = np.array([320., 264.])
            point = deproject(uv, float(depth[264, 320]), frame['K'],
                              frame['position_world_m'], frame['quat_world_from_optical_wxyz'])
            optical = rotation(frame['quat_world_from_optical_wxyz']).T @ (
                point - frame['position_world_m'])
            projected = np.asarray(frame['K']) @ optical
            np.testing.assert_allclose(projected[:2] / projected[2], uv, atol=1e-8)

    def test_robot_site_jacobian_matches_finite_difference(self):
        import mujoco
        a = self.adapter
        jp, jr = np.zeros((3, a.model.nv)), np.zeros((3, a.model.nv))
        mujoco.mj_jacSite(a.model, a.data, jp, jr, a.arm.site_id)
        original = a.data.site_xpos[a.arm.site_id].copy()
        for index, dof in zip(a.joints, a.dofs):
            scratch = mujoco.MjData(a.model)
            scratch.qpos[:] = a.data.qpos
            scratch.qpos[index] += 1e-6
            mujoco.mj_forward(a.model, scratch)
            derivative = (scratch.site_xpos[a.arm.site_id] - original) / 1e-6
            np.testing.assert_allclose(derivative, jp[:, dof], atol=1e-5)

    def test_public_cad_chain_matches_known_fixture_angles(self):
        import mujoco
        from tasks.thermal_open.geometry import lever
        from robot_base.geometry import rotation
        a = self.adapter
        scratch = mujoco.MjData(a.model)
        instrument = a.task.instrument
        for lid, latch in [(-1.9, -.94), (-1.9, 0), (0, 0)]:
            scratch.qpos[instrument.lid_qposadr] = lid
            scratch.qpos[instrument.lever_qposadr] = latch
            mujoco.mj_forward(a.model, scratch)
            point, quat = lever(lid, latch)
            np.testing.assert_allclose(point, scratch.site_xpos[instrument.lever_site], atol=1e-7)
            np.testing.assert_allclose(rotation(quat),
                                       scratch.site_xmat[instrument.lever_site].reshape(3, 3), atol=1e-7)

    def test_gripper_substeps_respect_episode_deadline(self):
        from robot_base.adapter import MotionLimitError
        a = self.adapter
        a.deadline = .004
        with self.assertRaisesRegex(MotionLimitError, 'deadline'):
            a.set_gripper_opening(.5)
        self.assertAlmostEqual(a.sim_time_s(), .004)


if __name__ == '__main__':
    unittest.main()
