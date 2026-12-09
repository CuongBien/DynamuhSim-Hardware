"""Keep one continuous odometry frame across EKF and LiDAR source changes."""
from __future__ import annotations

from bisect import bisect_left
import math

import numpy as np

from .adaptive_icp import between, compose, wrap
from .adaptive_timing import Timeline


def interpolate_pose(timeline: Timeline, stamp: int, max_gap_ns: int) -> np.ndarray | None:
    i = bisect_left(timeline.stamps, stamp)
    if i < len(timeline.stamps) and timeline.stamps[i] == stamp:
        return timeline.values[i]
    if i == 0 or i == len(timeline.stamps):
        return None
    left, right = timeline.stamps[i - 1:i + 1]
    if right - left > max_gap_ns:
        return None
    a, b = timeline.values[i - 1:i + 1]
    d = b - a
    d[2] = wrap(d[2])
    pose = a + d * ((stamp - left) / (right - left))
    pose[2] = wrap(pose[2])
    return pose


class ContinuousOdometry:
    """Integrate EKF increments and apply bounded corrections from an aligned LiDAR span."""

    def __init__(self) -> None:
        self.pose: np.ndarray | None = None
        self.ekf: np.ndarray | None = None
        self.anchor: tuple[np.ndarray, np.ndarray] | None = None
        self.target: tuple[np.ndarray, np.ndarray] | None = None

    def fallback(self) -> None:
        self.anchor = None
        self.target = None

    def set_adaptive(
        self, adaptive_at_scan: np.ndarray, ekf_at_scan: np.ndarray,
        max_correction_m: float, max_correction_rad: float,
    ) -> bool:
        if self.pose is None or self.ekf is None:
            return False
        if self.anchor is None:
            # Back-project the current published pose to the LiDAR stamp. The
            # two cumulative odometry frames can have arbitrary relative origins.
            selected_at_scan = compose(self.pose, between(self.ekf, ekf_at_scan))
            self.anchor = (adaptive_at_scan.copy(), selected_at_scan)
            self.target = None
            return True
        first_adaptive, first_selected = self.anchor
        selected_at_scan = compose(first_selected, between(first_adaptive, adaptive_at_scan))
        selected_now = compose(selected_at_scan, between(ekf_at_scan, self.ekf))
        error = between(self.pose, selected_now)
        if np.linalg.norm(error[:2]) > max_correction_m or abs(error[2]) > max_correction_rad:
            self.fallback()
            return False
        self.target = selected_at_scan, ekf_at_scan.copy()
        return True

    def advance(
        self, ekf: np.ndarray, dt: float, *,
        correction_mps: float, correction_radps: float,
        max_gap_s: float, max_speed_mps: float, max_speed_radps: float,
    ) -> bool:
        """Rebase discontinuous EKF epochs without publishing the jump."""
        if self.ekf is None:
            self.ekf = ekf.copy()
            self.pose = ekf.copy()
            return True
        assert self.pose is not None
        motion = between(self.ekf, ekf)
        self.ekf = ekf.copy()
        valid = (
            0 < dt <= max_gap_s
            and np.linalg.norm(motion[:2]) <= 0.025 + max_speed_mps * dt
            and abs(motion[2]) <= 0.035 + max_speed_radps * dt
        )
        if not valid:
            self.fallback()
            return False
        self.pose = compose(self.pose, motion)
        if self.target is not None:
            selected_at_scan, ekf_at_scan = self.target
            desired = compose(selected_at_scan, between(ekf_at_scan, ekf))
            error = between(self.pose, desired)
            limit = min(1.0, correction_mps * dt / max(1e-12, np.linalg.norm(error[:2])))
            error[:2] *= limit
            error[2] = math.copysign(min(abs(error[2]), correction_radps * dt), error[2])
            self.pose = compose(self.pose, error)
        return True
