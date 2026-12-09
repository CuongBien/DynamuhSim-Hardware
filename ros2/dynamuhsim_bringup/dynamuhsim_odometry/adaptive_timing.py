"""Timestamped motion and bounded RGB-D pairing for offline replay."""
from __future__ import annotations

from bisect import bisect_left, bisect_right
from dataclasses import dataclass

import numpy as np


def stamp_ns(stamp) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Timeline:
    def __init__(self, limit: int) -> None:
        self.stamps: list[int] = []
        self.values: list = []
        self.limit = limit

    def put(self, stamp: int, value) -> bool:
        i = bisect_left(self.stamps, stamp)
        added = i == len(self.stamps) or self.stamps[i] != stamp
        if added:
            self.stamps.insert(i, stamp)
            self.values.insert(i, value)
            if len(self.stamps) > self.limit:
                self.pop(0)
        else:
            self.values[i] = value
        return added

    def pop(self, index: int):
        return self.stamps.pop(index), self.values.pop(index)

    def last_before(self, stamp: int):
        i = bisect_right(self.stamps, stamp) - 1
        return (self.stamps[i], self.values[i]) if i >= 0 else (None, None)

    def nearest_index(self, stamp: int) -> int | None:
        i = bisect_left(self.stamps, stamp)
        candidates = range(max(0, i - 1), min(i + 1, len(self.stamps)))
        return min(candidates, key=lambda j: abs(stamp - self.stamps[j]), default=None)

    def fresh(self, stamp: int, max_age: int) -> bool:
        previous, value = self.last_before(stamp)
        return previous is not None and stamp - previous <= max_age and bool(value)


@dataclass
class MotionSample:
    twist: np.ndarray
    twist_cov: np.ndarray


def odom_at(timeline: Timeline, stamp: int, max_gap: int) -> MotionSample | None:
    i = bisect_left(timeline.stamps, stamp)
    if i < len(timeline.stamps) and timeline.stamps[i] == stamp:
        return timeline.values[i]
    if not 0 < i < len(timeline.stamps):
        return None
    left, right = timeline.stamps[i - 1:i + 1]
    if right - left > max_gap:
        return None
    a, b = timeline.values[i - 1:i + 1]
    fraction = (stamp - left) / (right - left)
    return MotionSample((1 - fraction) * a.twist + fraction * b.twist,
                        (1 - fraction) * a.twist_cov + fraction * b.twist_cov)


def ready(event_ns: int, arrival_ns: int, watermark_ns: int, wall_now_ns: int,
          reorder_ns: int, max_wall_ns: int) -> bool:
    """Progress on event time, with bounded wall-time drain at EOF and clock stalls."""
    return watermark_ns - event_ns >= reorder_ns or wall_now_ns - arrival_ns >= max_wall_ns
