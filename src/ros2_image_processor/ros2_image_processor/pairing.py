"""Match one snapshot of the node's bounded input queues, without ROS imports."""

import math

NS_PER_SECOND = 1_000_000_000
MAX_PAIRS_PER_CYCLE = 10


def stamp_ns(stamp):
    """Use the integer ROS time fields directly, including for dates far from zero."""
    return stamp.sec * NS_PER_SECOND + stamp.nanosec


def tolerance_ns(seconds):
    """The node's public parameter stays in seconds. Round once to the nearest ns."""
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("timestamp_tolerance must be finite and nonnegative")
    return round(seconds * NS_PER_SECOND)


def closest_stamp(target, stamps, tolerance):
    """Return the nearest available timestamp. Inputs share a time unit."""
    nearest = min(stamps, key=lambda ts: abs(target - ts), default=None)
    return (
        nearest if nearest is not None and abs(target - nearest) <= tolerance else None
    )


def pair_stamps(first, second, tolerance, limit=MAX_PAIRS_PER_CYCLE):
    """Select at most limit pairs in arrival order, using integer nanoseconds.

    Both inputs contain unique dictionary keys. A tie goes to the first
    available arrival in the second queue. A miss leaves the budget intact.
    The caller retains unmatched frames for later arrivals.
    """
    if tolerance < 0 or limit < 0:
        raise ValueError("tolerance and limit must be nonnegative")
    available = list(second)
    pairs = []
    for left in first:
        if not available or len(pairs) == limit:
            break
        right = closest_stamp(left, available, tolerance)
        if right is not None:
            pairs.append((left, right))
            available.remove(right)
    return pairs
