from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from examples.minimal_task import MockPlatform, ROOT, TOOL, VIEWS, main
from robot_base.agent_channel import AgentPolicy, exchange_files
from robot_base.controller import ContinuousController
from robot_base.preflight import inspect_platform
from robot_base.session import RobotSession


class MinimalTaskTests(unittest.TestCase):
    def test_clean_directory_generates_own_artifacts(self):
        with TemporaryDirectory(dir=ROOT) as temp:
            directory = Path(temp)
            summary = main(["demo", "--directory", str(directory)])
            self.assertEqual((summary["development_rounds"], summary["successes"], summary["planned_tests"]),
                             (1, 2, 2))
            for name in ("inspection/inspection.json", "calibration/qualification.json",
                         "run/freeze.json", "run/summary.json", "run/REPORT.md"):
                self.assertTrue((directory / name).is_file(), name)
            report = (directory / "run/REPORT.md").read_text(encoding="utf-8")
            self.assertIn("Minimal example task", report)
            self.assertIn("## Metrics", report)

    def test_inspection_rejects_evaluator_advancing_clock(self):
        platform = MockPlatform()
        arm = ContinuousController(platform, TOOL)
        evaluate = platform.evaluate

        def advancing_evaluator():
            platform.steps += 1
            return evaluate()

        platform.evaluate = advancing_evaluator
        with TemporaryDirectory() as temp, self.assertRaisesRegex(ValueError, "advanced the simulation clock"):
            inspect_platform(platform, arm, layout_id="practice", directory=Path(temp) / "inspection", views=VIEWS)

    def test_agent_reply_requires_current_image(self):
        platform = MockPlatform()
        arm = ContinuousController(platform, TOOL)

        def exchange(name, request):
            return {"measurement_id": request["observation"]["measurement_id"], "finish": True,
                    "viewed_images": ["old_frame.ppm"], "reason": "Old image"}

        with TemporaryDirectory() as temp:
            platform.reset("practice", Path(temp))
            session = RobotSession(arm, platform)
            with self.assertRaisesRegex(ValueError, "current observation"):
                AgentPolicy(exchange, VIEWS)(session)
            self.assertEqual(platform.steps, 0)

    def test_agent_wall_timeout_preserves_request(self):
        with TemporaryDirectory() as temp:
            directory = Path(temp)
            with self.assertRaisesRegex(TimeoutError, "wall-clock seconds"):
                exchange_files(directory, "decision_000", {"sample": True}, timeout_s=.01)
            self.assertTrue((directory / "decision_000.request.json").is_file())
