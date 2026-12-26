"""Run the node's time matcher on fixed synthetic bursts. Standard library only."""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "src/ros2_image_processor")
)
from ros2_image_processor.pairing import pair_stamps, tolerance_ns

MS = 1_000_000
ORIGIN = 1_750_000_000_000_000_000


def run():
    # Timings are offsets from the same synthetic epoch, measured in ns.
    cases = [
        (
            "Blocked prefix",
            [i * MS for i in range(10)] + [500 * MS],
            [502 * MS],
            0.005,
            [(500 * MS, 502 * MS)],
        ),
        (
            "Contested frame",
            [0, 3 * MS],
            [MS, 7 * MS],
            0.005,
            [(0, MS), (3 * MS, 7 * MS)],
        ),
        ("Adjacent stamps", [100, 101], [100, 101], 0, [(100, 100), (101, 101)]),
        ("At the limit", [0], [100 * MS], 0.1, [(0, 100 * MS)]),
        ("One ns outside", [0], [100 * MS + 1], 0.1, []),
    ]
    rows = []
    for name, left, right, seconds, expected in cases:
        a = [ORIGIN + t for t in left]
        b = [ORIGIN + t for t in right]
        pairs = pair_stamps(a, b, tolerance_ns(seconds))
        offsets = [(x - ORIGIN, y - ORIGIN) for x, y in pairs]
        if offsets != expected:
            raise RuntimeError(f"{name} expected {expected}, received {offsets}")
        rows.append(
            {
                "case": name,
                "a_ns": left,
                "b_ns": right,
                "pairs_ns": offsets,
                "tolerance_ns": tolerance_ns(seconds),
                "skew_ns": [abs(x - y) for x, y in pairs],
            }
        )
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--json", action="store_true", help="Print all offsets in integer nanoseconds."
    )
    if parser.parse_args().json:
        print(
            json.dumps(
                {"synthetic": True, "origin_ns": ORIGIN, "cases": run()}, indent=2
            )
        )
    else:
        print("Synthetic timing only. A and B are the node's two logical camera slots.")
        print("Case              Inputs A/B   Pairs   Absolute skew (ns)")
        for row in run():
            counts = f"{len(row['a_ns'])}/{len(row['b_ns'])}"
            skew = ", ".join(map(str, row["skew_ns"])) or "no partner"
            print(f"{row['case']:<18}{counts:>8}{len(row['pairs_ns']):>10}   {skew}")
        print(
            "All five snapshots matched their expected pairs. No ROS or model was run."
        )
