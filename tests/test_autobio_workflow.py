import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from robot_base.io import write_json
from robot_base.records import RecordError, TRACKING_RETRY_REQUIRED
from tasks.screw_tighten import run as screw
from tasks.thermal_open import decide
from tasks.thermal_open import run as thermal
from tasks.transfer_tube import run as transfer
from tasks.workflow import receive_review


class AutoBioWorkflowTests(unittest.TestCase):
    def test_all_task_entries_require_evidence_before_loading_the_platform(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary).resolve()
            for task, adapter in (
                (thermal, 'platform_adapter.autobio_v2'),
                (transfer, 'platform_adapter.autobio_transfer'),
                (screw, 'platform_adapter.autobio_screw_tighten'),
            ):
                with self.subTest(task=task.__name__), patch.dict('sys.modules', {adapter: None}), \
                        patch.object(task, 'ROOT', root), patch.object(task, 'RESULTS', root / 'fresh'):
                    with self.assertRaises(RecordError):
                        task.main(['test', 'test_200'])
                    self.assertFalse((root / 'fresh').exists())

    def test_review_retains_only_images_cited_from_the_current_measurement(self):
        observation = dict(measurement_id='final', cameras={'front': {'rgb': 'a.png'}, 'left': {'rgb': 'b.png'}})
        reply = dict(measurement_id='final', reason='Reviewed release and stability',
                     viewed_images=['b.png'], verdict='stable')
        self.assertEqual(receive_review(reply, observation).evidence, ('b.png',))
        with self.assertRaisesRegex(ValueError, 'current measurement'):
            receive_review(dict(reply, measurement_id='old'), observation)

    def test_single_arm_entries_observe_again_and_accept_one_recovery_action(self):
        for task in (thermal, transfer):
            with self.subTest(task=task.__name__), tempfile.TemporaryDirectory() as temporary:
                channel = Path(temporary)
                session = Mock(retry_pending=None, grasp_attempts=0, action_failed=False)
                session.capabilities.return_value = {"actions": ["hold", "move_relative", "close_gripper"]}
                session.observe.side_effect = [
                    {"measurement_id": str(index), "sim_time_s": float(index),
                     "cameras": {"front": {"rgb": f"frame_{index}.png"}}}
                    for index in range(3)
                ]

                def execute(actions, *, measurement_id):
                    self.assertEqual(len(actions), 1)
                    if measurement_id == "0":
                        session.retry_pending = TRACKING_RETRY_REQUIRED
                        return [{"action": actions[0].name, "status": TRACKING_RETRY_REQUIRED,
                                 "success": False, "stop_reason": "Path error"}]
                    self.assertEqual(measurement_id, "1")
                    self.assertEqual(actions[0].name, "hold")
                    session.retry_pending = None
                    return [{"action": "hold", "status": "completed", "success": True, "stop_reason": None}]

                session.execute_plan.side_effect = execute

                def decision(index, **command):
                    write_json(channel / f"decision_{index:03d}.json", {
                        "measurement_id": str(index), "viewed_images": [f"frame_{index}.png"],
                        "reason": "Current observation", **command,
                    })

                decision(0, actions=[{"name": "move_relative", "parameters": {"delta_world_m": [.01, 0, 0]}}])
                hold = {"name": "hold", "parameters": {"seconds": .1}}
                decision(1, actions=[hold, {"name": "close_gripper"}])
                decision(2, finish=True)
                with patch.object(task, "CHANNEL", channel), patch("builtins.print"), \
                        patch("tasks.workflow.time.sleep", side_effect=lambda _: decision(1, actions=[hold])):
                    task.policy(session)

                self.assertEqual(session.execute_plan.call_count, 2)
                self.assertTrue((channel / "decision_001.rejected_000.json").is_file())
                self.assertIn(TRACKING_RETRY_REQUIRED, (channel / "observation_001.json").read_text())

    def test_thermal_calculator_reuses_grounding_from_the_same_attempt(self):
        args = SimpleNamespace(stage='start', pixel=[1, 2], offset=[0, 0, 0], speed=.2,
                               angular=1.4, aperture=7 / 24, hold=.5, grip_speed=.08,
                               first_latch=-.64, angles=None, views=['table_cam_front'], reason='fixture')
        observation = dict(measurement_id='observed', cameras={'table_cam_front': {'rgb': 'proof.png'}})
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(decide, 'point_from_pixel', return_value={'point_world_m': [0., 0., 1.]}):
            channel = Path(directory)
            start = decide.build(args, observation, channel)
            args.stage = 'unlock'
            follow_up = decide.build(args, observation, channel)
            self.assertEqual(follow_up['public_grounding'], start['public_grounding'])
            self.assertEqual(start['actions'][3]['name'], 'close_gripper')
