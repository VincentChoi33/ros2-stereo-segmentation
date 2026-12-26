#!/usr/bin/env python3
"""Generate an offline, pixel-verifiable demonstration of the stitcher."""
import argparse
import json
import sys
from time import perf_counter_ns
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src" / "ros2_image_processor"))

from ros2_image_processor.stitching_utils import stitch_image_pair_homography  # noqa: E402


HEIGHT = 160
VIEW_WIDTH = 256
SHIFT = 144


def make_inputs():
    """Construct two overlapping crops of one known, synthetic scene."""
    width = VIEW_WIDTH + SHIFT
    y, x = np.indices((HEIGHT, width))
    scene = np.stack(
        ((40 + 2 * y) % 255, (55 + x) % 255, (95 + x + y) % 255),
        axis=-1,
    ).astype(np.uint8)
    for column in range(20, width, 40):
        cv2.line(scene, (column, 0), (column, HEIGHT - 1), (220, 220, 220), 1)
    for row in range(20, HEIGHT, 40):
        cv2.line(scene, (0, row), (width - 1, row), (220, 220, 220), 1)
    cv2.rectangle(scene, (30, 35), (95, 105), (230, 100, 35), -1)
    cv2.circle(scene, (200, 80), 33, (65, 190, 240), -1)
    cv2.rectangle(scene, (310, 50), (365, 125), (105, 220, 65), -1)
    cv2.putText(scene, "L", (50, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (16, 16, 16), 2)
    cv2.putText(scene, "O", (190, 87), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (16, 16, 16), 2)
    cv2.putText(scene, "R", (325, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (16, 16, 16), 2)
    left = scene[:, :VIEW_WIDTH].copy()
    right = scene[:, SHIFT:].copy()
    # The stitcher maps the first image into the second image's coordinates.
    transform = np.array([[1, 0, -SHIFT], [0, 1, 0], [0, 0, 1]], dtype=np.float64)
    return scene, left, right, transform


def make_preview(left, right, calibrated, fallback):
    """Create a labeled, unresized montage showing the actual output pixels."""
    canvas = np.full((662, 620, 3), (30, 30, 30), dtype=np.uint8)

    def label(text, x, y, scale=0.5, color=(235, 235, 235)):
        cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    def place(image, x, y):
        h, w = image.shape[:2]
        canvas[y:y + h, x:x + w] = image

    label("ROS 2 stereo stitcher | synthetic CPU check", 24, 30, 0.67)
    label("Two 256 px views with 112 px overlap", 24, 54, color=(180, 180, 180))
    label("Left view", 24, 82)
    label("Right view", 296, 82)
    place(left, 24, 92)
    place(right, 296, 92)
    label("Calibrated merge | 400 px | overlap reconstructed once", 24, 278)
    place(calibrated, 24, 288)
    label("Missing calibration | 512 px | overlap repeated", 24, 478)
    place(fallback, 24, 488)
    return canvas


def benchmark_stitch():
    """Time only the calibrated stitch, without disk, ROS or model work."""
    scene, left, right, transform = make_inputs()
    cv2.setNumThreads(1)
    for _ in range(10):
        stitch_image_pair_homography(left, right, transform)
    times = []
    for _ in range(101):
        start = perf_counter_ns()
        result = stitch_image_pair_homography(left, right, transform)
        times.append((perf_counter_ns() - start) / 1e6)
    if not np.array_equal(result, scene):
        raise RuntimeError("Timing output differs from the reference")
    print(f"Synthetic stitch only, OpenCV {cv2.__version__}, one thread, 101 calls: "
          f"median {np.median(times):.3f} ms, p95 {np.percentile(times, 95):.3f} ms",
          file=sys.stderr)


def run_demo(output_dir):
    output_dir = Path(output_dir)
    if output_dir.exists() and (not output_dir.is_dir() or any(output_dir.iterdir())):
        raise FileExistsError(f"Choose a new or empty output directory: {output_dir}")
    scene, left, right, transform = make_inputs()
    calibrated = stitch_image_pair_homography(left, right, transform)
    fallback = stitch_image_pair_homography(left, right, None)
    expected_fallback = np.hstack((left, right))
    if calibrated.shape != scene.shape or not np.array_equal(calibrated, scene):
        raise RuntimeError("Calibrated stitch does not reconstruct the known synthetic scene")
    if fallback.shape != expected_fallback.shape or not np.array_equal(fallback, expected_fallback):
        raise RuntimeError("Fallback does not match the expected side-by-side image")

    output_dir.mkdir(parents=True, exist_ok=True)
    images = {
        "reference.png": scene,
        "left.png": left,
        "right.png": right,
        "calibrated.png": calibrated,
        "fallback.png": fallback,
        "preview.png": make_preview(left, right, calibrated, fallback),
    }
    for name, image in images.items():
        ok, data = cv2.imencode(".png", image)
        if not ok:
            raise OSError(f"Could not encode {name}")
        with (output_dir / name).open("xb") as stream:
            stream.write(data.tobytes())

    summary = {
        "fixture": "synthetic_overlapping_crops",
        "image_shape_hwc": list(left.shape),
        "overlap_width_px": VIEW_WIDTH - SHIFT,
        "calibrated_shape_hwc": list(calibrated.shape),
        "fallback_shape_hwc": list(fallback.shape),
        "calibrated_max_absolute_pixel_error": int(
            np.abs(calibrated.astype(np.int16) - scene.astype(np.int16)).max()
        ),
        "fallback_matches_concatenated_inputs": True,
        "ros_runtime_executed": False,
        "semantic_segmentation_executed": False,
        "artifacts": list(images),
    }
    with (output_dir / "manifest.json").open("x", encoding="utf-8") as stream:
        print(json.dumps(summary, indent=2), file=stream)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir", type=Path,
        default=REPO_ROOT / "visualization_output" / "synthetic_demo",
    )
    parser.add_argument("--timing", action="store_true", help="Time the synthetic CPU stitch only")
    args = parser.parse_args()
    try:
        summary = run_demo(args.output_dir)
    except FileExistsError as exc:
        parser.error(str(exc))
    if args.timing:
        benchmark_stitch()
    print(json.dumps(summary, indent=2))
    print(f"Artifacts written to {args.output_dir.resolve()}")


if __name__ == "__main__":
    main()
