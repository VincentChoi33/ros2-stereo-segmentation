import tempfile
import unittest
from pathlib import Path

import yaml

from scripts.replay_evidence import DEFAULT, summarize


class ReplayEvidenceTests(unittest.TestCase):
    def test_recording_counts_are_not_timing_or_drop_measurements(self):
        result = summarize(DEFAULT, 1500)
        self.assertEqual(result["recorded_messages"], {"left_topic": 1712, "right_topic": 1714})
        self.assertAlmostEqual(result["recording_seconds"], 147.685321242)
        self.assertEqual(result["one_to_one_pair_ceiling"], 1712)
        self.assertEqual(result["gap_to_ceiling"], 212)
        self.assertAlmostEqual(result["fraction_of_ceiling"], 1500 / 1712)
        self.assertIsNone(result["confirmed_dropped_pairs"])
        self.assertIsNone(result["average_pairs_per_wall_second"])

    def test_explicit_window_only(self):
        self.assertEqual(summarize(DEFAULT, 50, 5)["average_pairs_per_wall_second"], 10)
        for count, seconds in [(1713, None), (-1, None), (1, 0), (1, float("nan"))]:
            with self.assertRaises(ValueError):
                summarize(DEFAULT, count, seconds)

    def test_order_independent_and_missing_topic_rejected(self):
        obj = yaml.safe_load(DEFAULT.read_text())
        topics = obj["rosbag2_bagfile_information"]["topics_with_message_count"]
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / "input.yaml"
            topics.reverse()
            file.write_text(yaml.safe_dump(obj))
            self.assertEqual(summarize(file, 1500), summarize(DEFAULT, 1500))
            topics.pop()
            file.write_text(yaml.safe_dump(obj))
            with self.assertRaises(ValueError):
                summarize(file, 1500)
