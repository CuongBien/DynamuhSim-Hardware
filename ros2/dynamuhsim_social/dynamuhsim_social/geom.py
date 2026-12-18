# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/geom.py
"""Hình học thuần numpy (không phụ thuộc ROS) để unit test được."""

from __future__ import annotations

import math

import numpy as np


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def transform_points(points: np.ndarray, translation, quaternion) -> np.ndarray:
    """points [N, 3] trong frame nguồn -> frame đích theo (t, q) của TransformStamped."""
    R = quat_to_matrix(*quaternion)
    return np.asarray(points, dtype=float) @ R.T + np.asarray(translation, dtype=float)


def invert(translation, quaternion):
    R = quat_to_matrix(*quaternion)
    Rt = R.T
    return Rt, -Rt @ np.asarray(translation, dtype=float)


def scan_to_points(ranges, angle_min: float, angle_inc: float, range_min: float, range_max: float):
    """LaserScan -> (points [N, 2], index [N]) chỉ các tia hợp lệ."""
    r = np.asarray(ranges, dtype=float)
    idx = np.flatnonzero(np.isfinite(r) & (r >= max(range_min, 1e-3)) & (r <= range_max))
    ang = angle_min + angle_inc * idx
    return np.stack([r[idx] * np.cos(ang), r[idx] * np.sin(ang)], -1), idx


def cluster_scan(points: np.ndarray, gap: float = 0.15, min_pts: int = 2,
                 min_width: float = 0.03, max_width: float = 0.8, merge_legs: float = 0.45):
    """Gom các điểm liên tiếp của scan thành cụm, trả tâm các cụm cỡ người (hoặc chân).

    Hai cụm chân cách nhau < merge_legs được gộp thành một tâm người.
    """
    if len(points) == 0:
        return np.zeros((0, 2))
    clusters, cur = [], [points[0]]
    for p in points[1:]:
        if np.linalg.norm(p - cur[-1]) <= gap:
            cur.append(p)
        else:
            clusters.append(np.array(cur))
            cur = [p]
    clusters.append(np.array(cur))
    cents = []
    for c in clusters:
        if len(c) < min_pts:
            continue
        width = np.linalg.norm(c[-1] - c[0])
        if min_width <= width <= max_width:
            cents.append(c.mean(0))
    cents = np.array(cents).reshape(-1, 2)
    # Gộp cặp chân.
    used = np.zeros(len(cents), dtype=bool)
    out = []
    for i in range(len(cents)):
        if used[i]:
            continue
        group = [cents[i]]
        used[i] = True
        for j in range(i + 1, len(cents)):
            if not used[j] and np.linalg.norm(cents[j] - cents[i]) < merge_legs:
                group.append(cents[j])
                used[j] = True
        out.append(np.mean(group, axis=0))
    return np.array(out).reshape(-1, 2)


def mask_scan_near(points_scan: np.ndarray, centers_scan: np.ndarray, radius: float) -> np.ndarray:
    """True cho các điểm scan nằm trong bán kính radius quanh bất kỳ tâm nào."""
    if len(points_scan) == 0 or len(centers_scan) == 0:
        return np.zeros(len(points_scan), dtype=bool)
    d = np.linalg.norm(points_scan[:, None, :] - centers_scan[None, :, :], axis=-1)
    return (d < radius).any(axis=1)
