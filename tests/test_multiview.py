import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
from cap.equipment import ROOT
from cap.geometry import deproject
from ablation.io import archive_depths, load_depth, write_json
from ablation.perception import locate, project
from ablation.report import paired


class MultiViewContracts(unittest.TestCase):
    def test_exact_paired_comparison(self):
        rows = []
        for i in range(10):
            rows += [{'mode': 'a', 'layout': str(i), 'success': False},
                     {'mode': 'b', 'layout': str(i), 'success': i < 8}]
        result = paired(rows, 'a', 'b')
        self.assertEqual(result['second_only_success'], 8)
        self.assertEqual(result['first_only_success'], 0)
        self.assertAlmostEqual(result['success_rate_difference'], .8)
        self.assertAlmostEqual(result['exact_mcnemar_two_sided_p'], .0078125)

    def test_projection_roundtrip_with_rotated_camera(self):
        camera = {'K': [[300, 0, 320], [0, 400, 240], [0, 0, 1]],
                  'position_world_m': [1, 2, 3], 'quat_world_from_optical_wxyz': [0, 1, 0, 0]}
        uv = [350, 270]
        p = deproject(uv, 2, camera['K'], camera['position_world_m'], camera['quat_world_from_optical_wxyz'])
        np.testing.assert_allclose(project(p, camera), uv)

    def test_camera_subset_is_enforced(self):
        with self.assertRaisesRegex(ValueError, 'declared camera subset'):
            locate({'cameras': {'top': {}, 'main': {}}}, 'top')

    def test_inconsistent_views_refuse_motion_target(self):
        camera = {'K': np.eye(3).tolist(), 'position_world_m': [0, 0, 0],
                  'quat_world_from_optical_wxyz': [1, 0, 0, 0]}
        def candidate(obs, name):
            return [{'point_world_m': [0, 0, 1 if name == 'top' else 1.3],
                     'score': 1, 'bbox_xyxy': [-2, -2, 2, 2]}]
        with patch('ablation.perception.candidates', side_effect=candidate):
            with self.assertRaisesRegex(ValueError, 'Cross-view disagreement'):
                locate({'measurement_id': 'x', 'cameras': {'top': camera, 'main': camera}}, 'top_main')

    def test_lossless_depth_archive(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'results') as directory:
            run = Path(directory)
            folder = run/'observations/obs_0000'
            folder.mkdir(parents=True)
            depth = np.array([[1., np.inf], [np.nan, 2.]], dtype=np.float32)
            path = folder/'top_depth.npy'
            np.save(path, depth)
            index = archive_depths(run)
            self.assertFalse(path.exists())
            self.assertEqual(len(index), 1)
            np.testing.assert_equal(load_depth(path), depth)

    def test_new_test_layouts_are_separate(self):
        rows = json.loads((ROOT/'config/multiview_layouts_20261106.json').read_text())['placements']
        old = json.loads((ROOT/'config/layouts.json').read_text())['placements']
        test = [p for p in rows if p['split'] == 'test']
        self.assertEqual(len(test), 20)
        previous = [np.array(p['group_offsets']['tube_and_rack']) for p in old]
        for row in [p for p in rows if p['split'] != 'regression']:
            xyz = np.array(row['group_offsets']['tube_and_rack'])
            self.assertGreaterEqual(min(np.linalg.norm(xyz-p) for p in previous), .01 - 1e-9)
            previous.append(xyz)


if __name__ == '__main__':
    unittest.main()
