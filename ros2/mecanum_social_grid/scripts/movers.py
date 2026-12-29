"""Walkers that only the LiDAR sees, beside or behind the robot, where YOLO has no camera image to name them.

The LiDAR tracker also calls walls and pillars moving while the robot drives. They stay where earlier scans already
hit something. A walker is where the scans before saw free floor.
"""

from collections import deque

import numpy as np

SECOND = 10**9
SPEED, MAX_RADIUS, MIN_HITS, RANGE = (0.3, 2.2), 0.42, 5, 5.0  # m/s, m, scans, m
KEEP_NS = SECOND  # an accepted walker survives this long without passing the checks again
# D435 view as in dynamic_perception.yaml, a little narrower. There YOLO decides who is a person.
VIEW, VIEW_RANGE, CAMERA_X = 0.50, (0.8, 6.0), 0.12


class Background:
    """How many scans, 1 to 15 s old, hit within radius of a place."""

    def __init__(self, radius=0.10, resolution=0.05, size=400, delay_ns=SECOND, keep_ns=15 * SECOND):
        self.resolution, self.size, self.delay, self.keep = resolution, size, delay_ns, keep_ns
        k = round(radius / resolution)
        u, v = np.meshgrid(np.arange(-k, k + 1), np.arange(-k, k + 1), indexing="ij")
        near = u * u + v * v <= k * k
        self.disc = np.stack([u[near], v[near]], 1)
        self.count = np.zeros(size * size, np.int16)  # the grid wraps around, 20 m wide
        self.waiting, self.used = deque(maxlen=100), deque()

    def add(self, ns, xy):
        self.waiting.append((ns, xy))

    def advance(self, now):
        while self.waiting and self.waiting[0][0] <= now - self.delay:
            ns, xy = self.waiting.popleft()
            cells = np.unique(np.floor(xy / self.resolution).astype(np.int64), axis=0)
            cells = (cells[:, None] + self.disc[None]).reshape(-1, 2) % self.size
            cells = np.unique(cells[:, 0] * self.size + cells[:, 1])
            self.count[cells] += 1
            self.used.append((ns, cells))
        while self.used and self.used[0][0] < now - self.keep:
            self.count[self.used.popleft()[1]] -= 1

    def hits(self, xy):
        i, j = np.floor(np.asarray(xy) / self.resolution).astype(np.int64) % self.size
        return int(self.count[i * self.size + j])


def in_view(xy, robot):
    x, y, yaw = robot
    dx, dy = xy[0] - x, xy[1] - y
    ahead = dx * np.cos(yaw) + dy * np.sin(yaw) - CAMERA_X
    side = -dx * np.sin(yaw) + dy * np.cos(yaw)
    return abs(np.arctan2(side, ahead)) < VIEW and VIEW_RANGE[0] <= np.hypot(ahead, side) <= VIEW_RANGE[1]


class Movers:
    def __init__(self, max_hits=8):
        self.background, self.max_hits = Background(), max_hits
        self.recent, self.accepted = {}, {}

    def scan(self, ns, xy):
        self.background.add(ns, np.asarray(xy, float).reshape(-1, 2))

    def select(self, ns, objects, robot):
        """IDs of the objects not named by YOLO that walk. robot: x, y, yaw in odom."""
        self.background.advance(ns)
        self.recent = {o.id: self.recent.get(o.id, deque(maxlen=5)) for o in objects}
        self.accepted = {k: t for k, t in self.accepted.items() if k in self.recent and ns - t <= KEEP_NS}
        chosen = set()
        for o in objects:
            xy = o.position.x, o.position.y
            if not np.isfinite(xy).all():
                continue
            seen = self.recent[o.id]
            seen.append(self.background.hits(xy))
            crowded = sorted(seen)[-2] if len(seen) > 1 else seen[0]  # one lucky or unlucky cell does not decide
            speed = np.hypot(o.velocity.x, o.velocity.y)
            # Confirmed track, MOTION_DYNAMIC
            if (o.tracking_state == 1 and o.motion_state == 2 and SPEED[0] <= speed <= SPEED[1]
                    and o.radius <= MAX_RADIUS and o.lidar_hits >= MIN_HITS and crowded < self.max_hits
                    and np.hypot(xy[0] - robot[0], xy[1] - robot[1]) <= RANGE and not in_view(xy, robot)):
                self.accepted[o.id] = ns
            if o.id in self.accepted and o.tracking_state != 0 and o.motion_state != 1:
                chosen.add(o.id)
        return chosen
