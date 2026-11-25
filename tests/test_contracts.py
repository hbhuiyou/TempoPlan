import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
import numpy as np
from platform_adapter.cap.client import RobotAPI
from platform_adapter.cap.geometry import deproject, rotation, vector3
from platform_adapter.cap.equipment import ROOT


class GeometryTests(unittest.TestCase):
    def test_optical_depth_and_extrinsics(self):
        # Camera looks down; pixel (+10,+20) maps right and -world-Y.
        K = [[100., 0, 50], [0, 100., 50], [0, 0, 1]]
        np.testing.assert_allclose(deproject([60, 70], 2, K, [1, 2, 3], [0, 1, 0, 0]), [1.2, 1.6, 1])

    def test_invalid_depth_and_motion(self):
        for depth in [0, -1, float('nan'), float('inf')]:
            with self.assertRaises(ValueError):
                deproject([0, 0], depth, np.eye(3), [0, 0, 0], [1, 0, 0, 0])
        for vector in [[.1, .1, 0], [float('nan'), 0, 0], [0, 0]]:
            with self.assertRaises(ValueError):
                vector3(vector, .1)

    def test_nonunit_quaternion(self):
        np.testing.assert_allclose(rotation([0, 2, 0, 0]), np.diag([1, -1, -1]))


class ExperimentTests(unittest.TestCase):
    def test_disjoint_paired_layouts(self):
        rows = json.loads((ROOT / 'platform_adapter/config/layouts.json').read_text())['placements']
        self.assertEqual(sum(r['split'] == 'test' for r in rows), 10)
        self.assertEqual(sum(r['split'] == 'dev' for r in rows), 3)
        self.assertEqual(len({json.dumps(r['group_offsets'], sort_keys=True) for r in rows}), 13)
        for row in rows:
            x, y, z = row['group_offsets']['tube_and_rack']
            self.assertTrue(-.30 <= x <= -.05 and -.15 <= y <= .15 and z == 0)

    def test_rpc_failure_is_reported(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            root = Path(folder)
            (root / 'requests').mkdir()
            (root / 'replies').mkdir()
            def server():
                while not list((root / 'requests').glob('*.json')):
                    time.sleep(.005)
                request = next((root / 'requests').glob('*.json'))
                (root / 'replies' / request.name).write_text(json.dumps({'error': 'invalid measurement_id'}))
            worker = threading.Thread(target=server)
            worker.start()
            with self.assertRaisesRegex(RuntimeError, 'invalid measurement_id'):
                RobotAPI(root, timeout=2).move_relative([.001, 0, 0], 'unknown')
            worker.join()


if __name__ == '__main__':
    unittest.main()
