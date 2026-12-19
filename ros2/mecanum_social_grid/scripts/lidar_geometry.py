"""Raw LaserScan candidates and late LiDAR + depth fusion in odom. Geometry only."""

from collections import deque

import numpy as np
from depth_geometry import combine
from scipy.spatial.transform import Rotation, Slerp
from tracking import assign

MAX_SKEW_NS = 60_000_000  # LiDAR mid-scan vs depth acquisition
MAX_AGE_NS = 250_000_000
RETRY_NS = 180_000_000  # keep one pair while odometry catches up
# Past this age (from mid-scan) a scan without a depth partner is used LiDAR-only:
# a dropped or late camera frame must not stop the grid or reset track IDs.
LIDAR_ONLY_NS = 120_000_000


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def scan_span(msg):
    length = msg.time_increment * (len(msg.ranges) - 1)
    if not 0 <= length <= 0.25:
        raise ValueError("Bad LaserScan timing")
    return round(length * 1e9)


def lidar(ranges, angle, step, rmin, rmax, first, last=None):
    """Jump-distance segmentation. Optional start/end poses compensate scan motion."""
    r = np.asarray(ranges, dtype=float)
    if (
        r.ndim != 1
        or len(r) < 2
        or not np.isfinite([angle, step, rmin, rmax]).all()
        or step == 0
        or rmax <= rmin
        or not np.any(np.isfinite(r) & (r >= rmin) & (r <= rmax))
    ):
        raise ValueError("Invalid or empty LaserScan")
    idx = np.flatnonzero((r >= max(0.16, rmin)) & (r <= min(5.0, rmax)))
    if len(idx) < 2:
        return np.empty((0, 2))
    theta = angle + step * idx
    pts = r[idx, None] * np.stack(
        [np.cos(theta), np.sin(theta), np.zeros_like(theta)], 1
    )
    if last is None:
        pts = first[1].apply(pts) + first[0]
    else:
        t = idx / (len(r) - 1)
        rot = Slerp([0.0, 1.0], Rotation.concatenate([first[1], last[1]]))
        pts = rot(t).apply(pts) + first[0] + t[:, None] * (last[0] - first[0])
    gap = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
    cuts = (np.diff(idx) > 1) | (gap > 0.07 + 1.5 * abs(step) * r[idx[:-1]])
    groups = np.split(pts[:, :2], np.flatnonzero(cuts) + 1)
    if (
        len(groups) > 1
        and idx[0] == 0
        and idx[-1] == len(r) - 1
        and abs(step) * len(r) >= 6.25
        and np.linalg.norm(groups[0][0] - groups[-1][-1]) < 0.10
    ):
        groups[0] = np.concatenate([groups.pop(), groups[0]])
    parts = []
    for g in groups:
        if len(g) < 3:
            continue
        width = np.linalg.norm(np.ptp(g, axis=0))
        if 0.04 <= width <= 0.85:
            parts.append((np.median(g, axis=0), width))
    return combine(parts)


def drop_self_hits(msg, base_laser, half_length, half_width):
    """Mask returns inside the chassis box in base_footprint, as E09 filter_self_hits."""
    r = np.asarray(msg.ranges, dtype=float)
    theta = msg.angle_min + msg.angle_increment * np.arange(len(r))
    with np.errstate(invalid="ignore"):
        xyz = r[:, None] * np.stack(
            [np.cos(theta), np.sin(theta), np.zeros_like(theta)], 1
        )
        xy = base_laser[1].apply(np.nan_to_num(xyz))[:, :2] + base_laser[0][:2]
    inside = (abs(xy[:, 0]) <= half_length) & (abs(xy[:, 1]) <= half_width)
    return np.where(inside & np.isfinite(r), np.nan, r)


def read_scan(msg, lookup, reverse_beam_time=False, ranges=None):
    """lookup(frame, ns) -> (translation, Rotation) of the laser in odom."""
    first = stamp_ns(msg)
    span = scan_span(msg)
    frame = msg.header.frame_id
    start = lookup(frame, first)
    end = lookup(frame, first + span) if span else None
    if span and reverse_beam_time:
        # RPLIDAR C1 with inverted:=false publishes the last measured beam first.
        start, end = end, start
    return lidar(
        msg.ranges if ranges is None else ranges,
        msg.angle_min,
        msg.angle_increment,
        msg.range_min,
        msg.range_max,
        start,
        end,
    )


def fuse(scan, camera, gate=0.35):
    """Late association in one metric frame. Equal weights, retain unmatched observations."""
    matches = assign(scan, camera, gate)
    fused = [(scan[i] + camera[j]) * 0.5 for i, j in matches]
    for k, points in enumerate((scan, camera)):
        used = {pair[k] for pair in matches}
        fused.extend(p for i, p in enumerate(points) if i not in used)
    return np.asarray(fused).reshape(-1, 2), len(matches)


class Pairer:
    """Pair each scan (at mid-scan) with the nearest depth frame, each used at most once.

    next() returns (t, scan, depth or None, skew_s or None). LiDAR is the backbone:
    depth never produces a frame on its own.
    """

    def __init__(self):
        self.queues = {"lidar": deque(maxlen=12), "depth": deque(maxlen=12)}
        self.last = -1
        self.pending = None

    def add(self, key, msg):
        t = stamp_ns(msg)
        if t <= 0 or not msg.header.frame_id:
            raise ValueError("Missing stamp/frame")
        if key == "lidar":
            t += scan_span(msg) // 2
        queue = self.queues[key]
        if not queue or t > queue[-1][0]:
            queue.append((t, msg))

    def next(self, now):
        # Do not continually replace a pair awaiting odometry with a newer pair.
        if self.pending is None or now - self.pending[0] > RETRY_NS:
            self.pending = self._choose(now)
        return self.pending

    def _choose(self, now):
        for q in self.queues.values():
            while q and (q[0][0] <= self.last or q[0][0] < now - MAX_AGE_NS):
                q.popleft()
        if not self.queues["lidar"]:
            return None
        pairs = [
            (l, d)
            for l in self.queues["lidar"]
            for d in self.queues["depth"]
            if abs(l[0] - d[0]) <= MAX_SKEW_NS
        ]
        if not pairs:
            t, scan = self.queues["lidar"][-1]
            return (t, scan, None, None) if now - t >= LIDAR_ONLY_NS else None
        # Prefer recent data under load, then the nearest depth frame.
        l, d = min(pairs, key=lambda p: (-p[0][0], abs(p[0][0] - p[1][0])))
        return max(l[0], d[0]), l[1], d[1], abs(l[0] - d[0]) * 1e-9

    def consume(self, t):
        self.pending = None
        self.last = t
