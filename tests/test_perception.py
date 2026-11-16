import gzip
from pathlib import Path
import tempfile
import unittest

import numpy as np

from robot_base.perception import point_from_pixel, point_from_region


class PerceptionTests(unittest.TestCase):
    def observation(self, depth):
        return {"measurement_id": "image-01", "cameras": {
            "custom_rgbd": {
                "depth_m": depth, "K": [[2, 0, 2], [0, 2, 2], [0, 0, 1]],
                "quat_world_from_optical_wxyz": [1, 0, 0, 0],
                "position_world_m": [.1, .2, .3],
            },
            "color_only": {},
        }}

    def test_named_view_and_in_memory_optical_depth(self):
        result = point_from_pixel(self.observation(np.ones((5, 5))), "custom_rgbd", [3, 2])
        np.testing.assert_allclose(result["point_world_m"], [.6, .2, 1.3])
        self.assertEqual(result["measurement_id"], "image-01")

    def test_archive_path_and_front_surface_region(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "depth.npy.gz"
            with gzip.open(path, "wb") as handle:
                np.save(handle, np.ones((5, 5)))
            obs = self.observation(path)
            result = point_from_region(obs, "custom_rgbd", [2, 2], [0, 0, 5, 5])
        np.testing.assert_allclose(result["point_world_m"], [.1, .2, 1.3])

    def test_color_only_view_has_no_depth(self):
        with self.assertRaisesRegex(ValueError, "calibrated depth"):
            point_from_pixel(self.observation(np.ones((5, 5))), "color_only", [2, 2])
