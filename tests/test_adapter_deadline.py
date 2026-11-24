"""Adapters must publish the platform's original task deadline on every engine."""
import importlib.util
import types
import unittest

HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None


@unittest.skipUnless(HAS_MUJOCO, "MuJoCo is not installed in this environment")
class AutoBioDeadlineContract(unittest.TestCase):
    def test_single_arm_adapter_publishes_the_task_deadline(self):
        from platform_adapter.autobio import AutoBioAdapter

        adapter = types.SimpleNamespace(deadline=None, task=types.SimpleNamespace(time_limit=22.5))
        self.assertEqual(AutoBioAdapter.task_deadline_s(adapter, "dev_0"), 22.5)

    def test_dual_arm_adapter_publishes_the_task_deadline(self):
        from platform_adapter.autobio_dual import AutoBioDualAdapter

        adapter = types.SimpleNamespace(deadline=45.0)
        self.assertEqual(AutoBioDualAdapter.task_deadline_s(adapter, "dev_0"), 45.0)
