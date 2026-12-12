import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "ros2_image_processor"))
from ros2_image_processor.runtime_config import build_runtime_config
from ros2_image_processor.stitching_utils import (
    load_homography_matrix,
    simple_crop,
    stitch_image_pair_homography,
)


class ImageTests(unittest.TestCase):
    def test_explicit_empty_environment_ignores_shell(self):
        with patch.dict("os.environ", {"ROS2_WS_ROOT": "/unexpected"}):
            self.assertEqual(build_runtime_config(environ={})["homography_matrix_path"],
                             Path("/ros2_ws/homography_matrix.npy"))

    def test_malformed_calibration_uses_side_by_side_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "matrix.npy"
            for matrix in (np.eye(2), np.zeros((3, 3)), np.full((3, 3), np.nan)):
                np.save(path, matrix)
                self.assertIsNone(load_homography_matrix(path))
            np.save(path, np.eye(3))
            np.testing.assert_array_equal(load_homography_matrix(path), np.eye(3))
        frame = np.full((6, 8, 3), 64, dtype=np.uint8)
        merged = stitch_image_pair_homography(frame, frame, None)
        self.assertEqual(merged.shape, (6, 16, 3))

    def test_identity_covers_larger_second_image(self):
        first = np.zeros((4, 6, 3), dtype=np.uint8)
        second = np.full((6, 8, 3), 42, dtype=np.uint8)
        np.testing.assert_array_equal(stitch_image_pair_homography(first, second, np.eye(3)), second)

    def test_small_uniform_crop_finishes(self):
        for size in (2, 8, 12):
            image = np.full((size, size, 3), 100, dtype=np.uint8)
            np.testing.assert_array_equal(simple_crop(image), image)
