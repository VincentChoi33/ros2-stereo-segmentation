"""Distinguish source counts, a reported pair count, and elapsed wall time."""
import argparse
import json
import math
from pathlib import Path

import yaml

DEFAULT = Path(__file__).resolve().parents[1] / "rosbag2_2025_06_16-15_16_29" / "metadata.yaml"
TOPICS = [f"/realsense/{side}/color/image_raw_throttle" for side in ("left", "right")]


def summarize(path, processed, elapsed=None):
    bag = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["rosbag2_bagfile_information"]
    counts = {}
    for item in bag["topics_with_message_count"]:
        topic = item["topic_metadata"]["name"]
        if topic not in TOPICS:
            continue
        count = item["message_count"]
        if topic in counts or type(count) is not int or count < 1:
            raise ValueError(f"Invalid or duplicate topic count for {topic}")
        counts[topic] = count
    if len(counts) != 2:
        raise ValueError("Both recorded camera topics are required")
    left, right = (counts[topic] for topic in TOPICS)
    ceiling = min(left, right)
    if type(processed) is not int or not 0 <= processed <= ceiling:
        raise ValueError("The processed count must fit the one-to-one pair ceiling")
    if elapsed is not None and (not math.isfinite(elapsed) or elapsed <= 0):
        raise ValueError("Elapsed seconds must be finite and positive")
    return {
        "recorded_messages": {"left_topic": left, "right_topic": right},
        "recording_seconds": bag["duration"]["nanoseconds"] / 1e9,
        "one_to_one_pair_ceiling": ceiling,
        "reported_processed_pairs": processed,
        "fraction_of_ceiling": processed / ceiling,
        "gap_to_ceiling": ceiling - processed,
        "confirmed_dropped_pairs": None,
        "elapsed_wall_seconds": elapsed,
        "average_pairs_per_wall_second": None if elapsed is None else processed / elapsed,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--metadata", type=Path, default=DEFAULT)
    parser.add_argument("--processed", type=int, required=True, help="Count from a separate replay log")
    parser.add_argument("--elapsed", type=float, help="Wall seconds for that same replay window")
    args = parser.parse_args()
    print(json.dumps(summarize(args.metadata, args.processed, args.elapsed), indent=2))
