import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]


class SyntheticDemoTests(unittest.TestCase):
    def test_command_generates_pixel_verified_artifacts_from_any_cwd(self):
        with tempfile.TemporaryDirectory() as tmp:
            workdir = Path(tmp)
            output = workdir / "demo"
            result = subprocess.run(
                [
                    sys.executable,
                    str(REPO_ROOT / "scripts" / "synthetic_stitch_demo.py"),
                    "--output-dir", str(output),
                ],
                cwd=workdir,
                check=True,
                capture_output=True,
                text=True,
            )
            summary = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
            self.assertIn("Artifacts written to", result.stdout)
            self.assertEqual(summary["overlap_width_px"], 112)
            self.assertEqual(summary["calibrated_max_absolute_pixel_error"], 0)
            self.assertFalse(summary["ros_runtime_executed"])
            self.assertFalse(summary["semantic_segmentation_executed"])

            images = {}
            for name in summary["artifacts"]:
                images[name] = cv2.imread(str(output / name))
                self.assertIsNotNone(images[name], name)
            reference = images["reference.png"]
            self.assertEqual(reference.shape, (160, 400, 3))
            self.assertEqual(images["preview.png"].shape, (662, 620, 3))
            np.testing.assert_array_equal(images["left.png"], reference[:, :256])
            np.testing.assert_array_equal(images["right.png"], reference[:, 144:])
            np.testing.assert_array_equal(images["calibrated.png"], reference)
            np.testing.assert_array_equal(
                images["fallback.png"], np.hstack((images["left.png"], images["right.png"]))
            )


class OutputSafetyTests(unittest.TestCase):
    def test_existing_demo_file_is_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            existing = Path(tmp) / "preview.png"
            existing.write_bytes(b"keep this file")
            result = subprocess.run([sys.executable, str(REPO_ROOT / "scripts/synthetic_stitch_demo.py"),
                                     "--output-dir", tmp], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual(existing.read_bytes(), b"keep this file")
            self.assertEqual(list(Path(tmp).iterdir()), [existing])

    def test_exposure_change_preserves_geometry_but_changes_seam(self):
        from scripts.synthetic_stitch_demo import make_inputs, SHIFT, stitch_image_pair_homography
        scene, left, right, transform = make_inputs()
        dark = (right.astype(np.uint16) * 3 // 4).astype(np.uint8)
        out = stitch_image_pair_homography(left, dark, transform)
        self.assertEqual(out.shape, scene.shape)
        np.testing.assert_array_equal(out[:, :SHIFT], scene[:, :SHIFT])
        np.testing.assert_array_equal(out[:, SHIFT:], dark)
        self.assertGreater(np.abs(out.astype(float) - scene).max(), 0)


if __name__ == "__main__":
    unittest.main()
