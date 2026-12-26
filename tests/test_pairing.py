"""Exercise timing independently of ROS transport and then through the node's callbacks."""

import importlib.util
import itertools
import json
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src/ros2_image_processor"
sys.path.insert(0, str(PACKAGE))
from ros2_image_processor.pairing import pair_stamps, stamp_ns, tolerance_ns


class SnapshotTests(unittest.TestCase):
    def test_integer_epoch_and_inclusive_boundary(self):
        a, b = [
            stamp_ns(SimpleNamespace(sec=1_750_000_000, nanosec=n)) for n in (100, 101)
        ]
        self.assertEqual(b - a, 1)
        self.assertEqual(pair_stamps([a, b], [b, a], 0), [(a, a), (b, b)])
        limit = tolerance_ns(0.1)
        self.assertEqual(limit, 100_000_000)
        self.assertEqual(pair_stamps([a], [a + limit + 1], limit), [])
        self.assertEqual(pair_stamps([a], [a - limit], limit), [(a, a - limit)])
        for invalid in (float("nan"), float("inf"), -0.001):
            with self.assertRaises(ValueError):
                tolerance_ns(invalid)

    def test_first_arrival_breaks_ties_and_empty_queues_are_allowed(self):
        self.assertEqual(pair_stamps([10], [13, 7], 3), [(10, 13)])
        self.assertEqual(pair_stamps([10], [7, 13], 3), [(10, 7)])
        for a, b in [([], [1]), ([1], []), ([], [])]:
            self.assertEqual(pair_stamps(a, b, 1), [])
        self.assertEqual(pair_stamps([1], [1], 1, limit=0), [])

    def test_all_small_queues_obey_the_selection_contract(self):
        # Verify each decision from the remaining candidates. This checks
        # missed matches as well as duplicate or out-of-tolerance pairs.
        queues = [q for n in range(5) for q in itertools.permutations([0, 1, 3, 6], n)]
        for first in queues:
            for second in queues:
                pairs = pair_stamps(first, second, 2, limit=2)
                self.assertLessEqual(len(pairs), 2)
                used = set()
                cursor = 0
                for a in first:
                    if cursor == 2:
                        break
                    choices = sorted(
                        (abs(a - b), i, b)
                        for i, b in enumerate(second)
                        if b not in used and abs(a - b) <= 2
                    )
                    if not choices:
                        continue
                    self.assertLess(cursor, len(pairs))
                    self.assertEqual(pairs[cursor], (a, choices[0][2]))
                    used.add(pairs[cursor][1])
                    cursor += 1
                self.assertEqual(cursor, len(pairs))

    def test_cli_runs_without_site_packages(self):
        cmd = [
            sys.executable,
            "-I",
            "-S",
            str(ROOT / "scripts/synthetic_pairing_demo.py"),
            "--json",
        ]
        report = json.loads(subprocess.check_output(cmd, text=True))
        self.assertTrue(report["synthetic"])
        self.assertEqual([len(c["pairs_ns"]) for c in report["cases"]], [1, 2, 2, 1, 0])


def load_node():
    """Stub only unavailable ROS imports. Keep the actual queue and image functions."""
    modules = {
        key: ModuleType(key)
        for key in (
            "rclpy",
            "rclpy.node",
            "sensor_msgs",
            "sensor_msgs.msg",
            "cv_bridge",
        )
    }
    modules["rclpy.node"].Node = object
    modules["sensor_msgs.msg"].Image = object
    modules["cv_bridge"].CvBridge = object
    path = PACKAGE / "ros2_image_processor/image_processor_node.py"
    spec = importlib.util.spec_from_file_location("pairing_node_under_test", path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module.ImageProcessorNode


class CallbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.node_type = load_node()

    def setUp(self):
        node = self.node_type.__new__(self.node_type)
        self.node = node
        self.log = Mock()
        self.published = []
        node.get_logger = lambda: self.log
        node.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: 0)
        )
        node.left_image_lock = threading.Lock()
        node.right_image_lock = threading.Lock()
        node.left_images, node.right_images = {}, {}
        node.total_left_received = node.total_right_received = 0
        node.processed_count = node.matched_pairs = node.saved_count = 0
        node.timestamp_tolerance = 0.005
        node.enable_crop = node.enable_segmentation = node.rotate_left = (
            node.rotate_right
        ) = False
        node.stitching_method = "side_by_side"
        node.save_image = Mock()
        node.save_every_n = 1
        node.bridge = SimpleNamespace(
            imgmsg_to_cv2=lambda msg, fmt: msg.pixels,
            cv2_to_imgmsg=lambda arr, fmt: SimpleNamespace(
                pixels=arr, header=SimpleNamespace()
            ),
        )
        node.processed_image_pub = SimpleNamespace(
            publish=lambda msg: self.published.append(msg.pixels)
        )

    def feed(self, channel, times):
        callback = (
            self.node.left_camera_callback
            if channel == "a"
            else self.node.right_camera_callback
        )
        for i, ns in enumerate(times):
            stamp = SimpleNamespace(sec=1_750_000_000, nanosec=ns)
            value = (10 if channel == "a" else 110) + i
            callback(
                SimpleNamespace(
                    header=SimpleNamespace(stamp=stamp),
                    pixels=np.full((2, 3, 3), value, np.uint8),
                )
            )
        self.log.error.assert_not_called()

    def test_legacy_seconds_helper_keeps_its_units(self):
        self.assertEqual(self.node.find_matching_timestamp(1.0, [1.01, 1.003]), 1.003)
        self.assertIsNone(self.node.find_matching_timestamp(1.0, [1.01]))
        self.assertEqual(self.node.find_matching_timestamp(1.0, [1.01], 0.02), 1.01)

    def test_stale_prefix_does_not_starve_a_valid_tail(self):
        self.feed("a", [i * 1_000_000 for i in range(10)] + [500_000_000])
        self.feed("b", [502_000_000])
        self.node.process_and_save()
        self.assertEqual(self.node.matched_pairs, 1)
        self.assertEqual(len(self.node.left_images), 10)
        self.assertEqual(len(self.node.right_images), 0)
        np.testing.assert_array_equal(self.published[0][0, :, 0], [20] * 3 + [110] * 3)
        self.feed("b", [0])
        self.node.process_and_save()
        self.assertEqual(len(self.published), 2)
        self.log.error.assert_not_called()

    def test_one_to_one_consumption_in_one_cycle(self):
        self.feed("a", [0, 3_000_000])
        self.feed("b", [1_000_000, 7_000_000])
        self.node.process_and_save()
        self.assertEqual(len(self.published), 2)
        for i, pixels in enumerate(self.published):
            np.testing.assert_array_equal(pixels[0, :, 0], [10 + i] * 3 + [110 + i] * 3)
        self.node.process_and_save()
        self.assertEqual(len(self.published), 2)
        self.log.error.assert_not_called()

    def test_distinct_epoch_stamps_remain_distinct_and_cycle_limit_is_preserved(self):
        self.node.timestamp_tolerance = 0
        self.feed("a", list(range(101)))
        self.feed("b", list(range(1, 14)))
        self.assertEqual(len(self.node.left_images), 100)
        self.node.process_and_save()
        self.assertEqual(len(self.published), 10)
        self.node.process_and_save()
        self.assertEqual(len(self.published), 13)
        self.assertEqual(len(self.node.left_images), 87)
        self.log.error.assert_not_called()

    def test_replacement_during_stitch_is_not_deleted(self):
        self.feed("a", [0])
        self.feed("b", [0])
        stitch = self.node.stitch_images

        def replace(a, b):
            self.assertFalse(self.node.left_image_lock.locked())
            self.assertFalse(self.node.right_image_lock.locked())
            self.feed("a", [0])
            return stitch(a, b)

        self.node.stitch_images = replace
        self.node.process_and_save()
        self.assertEqual(len(self.node.left_images), 1)
        self.assertEqual(len(self.node.right_images), 0)
        self.assertEqual(len(self.published), 1)
