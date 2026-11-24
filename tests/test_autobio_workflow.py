import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robot_base.records import RecordError
from tasks.screw_tighten import run as screw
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
