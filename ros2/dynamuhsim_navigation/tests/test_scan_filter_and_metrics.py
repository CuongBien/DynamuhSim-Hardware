"""Unit tests for E08.6C.2 scan_range_filter and geometric SLAM metrics."""
from __future__ import annotations

import math
import os
import sys

import numpy as np
import pytest

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from dynamuhsim_control.offline_slam_utils import filter_laser_scan_ranges  # noqa: E402
from dynamuhsim_control.slam_metrics import compute_corridor_map_metrics  # noqa: E402


def test_filter_laser_scan_ranges_drops_beyond_cutoff_without_false_obstacles():
    raw = [0.08, 0.5, 2.9, 3.01, 4.9, 5.2, 8.5, math.inf, math.nan]
    filtered, kept, rejected = filter_laser_scan_ranges(
        raw,
        sensor_range_min=0.05,
        sensor_range_max=16.0,
        filter_min_m=0.12,
        filter_max_m=5.0,
        replace_with="nan",
    )
    assert kept == 4  # 0.5, 2.9, 3.01, 4.9
    assert rejected == 3  # 0.08 (<0.12), 5.2, 8.5
    assert math.isnan(filtered[0])
    assert filtered[1] == pytest.approx(0.5)
    assert filtered[2] == pytest.approx(2.9)
    assert filtered[3] == pytest.approx(3.01)
    assert filtered[4] == pytest.approx(4.9)
    # Filtered-out beams must be NaN, NEVER clamped to 5.0
    assert math.isnan(filtered[5])
    assert math.isnan(filtered[6])
    assert math.isnan(filtered[7])
    assert math.isnan(filtered[8])


def test_filter_laser_scan_counts_and_inf_mode():
    raw = [0.5, 2.5, 3.5, 7.5]
    filtered, kept, rejected = filter_laser_scan_ranges(
        raw,
        sensor_range_min=0.05,
        sensor_range_max=16.0,
        filter_min_m=0.12,
        filter_max_m=3.0,
        replace_with="inf",
    )
    assert (kept, rejected) == (2, 2)
    assert filtered[:2] == pytest.approx([0.5, 2.5])
    assert math.isinf(filtered[2]) and math.isinf(filtered[3])


def _make_synthetic_corridor(duplicate_upper: bool) -> np.ndarray:
    """Create 2D occupied coordinates for a 20m x 2m corridor at 0.03m grid."""
    xs = np.arange(-10.0, 10.0, 0.03)
    pts = []
    # Lower wall at y = -1.0
    for x in xs:
        pts.append((x, -1.0))
        pts.append((x, 1.0))
        if duplicate_upper and -6.0 <= x <= 6.0:
            # Skewed duplicate upper wall separated by ~0.18..0.30m
            pts.append((x, 1.24 + 0.005 * x))
    return np.array(pts, dtype=np.float64)


def test_corridor_metrics_detect_duplicate_wall():
    clean_xy = _make_synthetic_corridor(duplicate_upper=False)
    dup_xy = _make_synthetic_corridor(duplicate_upper=True)
    dummy_mask = np.zeros((10, 10), dtype=bool)

    m_clean = compute_corridor_map_metrics(dummy_mask, dummy_mask, 0.03, clean_xy)
    m_dup = compute_corridor_map_metrics(dummy_mask, dummy_mask, 0.03, dup_xy)

    assert m_clean["duplicate_wall_slice_frac"] == 0.0
    assert m_clean["upper_wall_rms_m"] < 0.02
    assert m_clean["corridor_width_median_m"] == pytest.approx(2.0, abs=0.05)

    assert m_dup["duplicate_wall_slice_frac"] > 0.5
    assert m_dup["duplicate_wall_sep_mean_m"] > 0.15
    assert m_dup["wall_thickness_p90_m"] > 0.15
