"""Deadlocks in a small world: walls, LiDAR, costmaps, people who react, and the real MPPI with the real forecast network.

    world.py run  OUT_PREFIX SETTINGS.json --program optimizer_probe --models FOLDER [--seeds 4] [--only doorway,head_on] [--shard k/n]
    world.py show 'OUT_PREFIX-*.pkl'

closed_loop.py has recorded people on an empty floor. Nothing can get stuck there. Here the robot has walls and unmapped
boxes, and people stop in front of it, wait for it, or stand in a doorway. Simulated as on the robot:
    LiDAR 10 Hz, 500 rays, local costmap 5 Hz and 3 x 3 m, global costmap and route 1 Hz with the same inflation;
    velocity_smoother, collision_monitor (FootprintApproach) and the recovery tree of navigate_with_backoff.xml;
    people known when the LiDAR has a line of sight and the camera sees them (1.15 rad) or they walk, 0.12 s late, 3 cm noise.
Not simulated: wheel slip, wrong detections, localisation errors. A result here is not a result of the real robot.
SETTINGS.json as for explore.py: {"name": {"profile": "jmid", "near_far", "dual" or "none"
(no AI: only LiDAR, costmaps, collision_monitor and recovery), "memory": seconds, "nav": one of NAV, ...parameters of SocialGridCritic}}.
"""

import argparse
import glob
import json
import os
from pathlib import Path
import pickle
import struct
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

PKG = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(PKG / "tools/ablation"), str(PKG / "test"), str(PKG / "scripts"), str(PKG.parent / "dynamuhsim_navigation")]

RES, DT, NS = 0.03, 0.05, 10**9
HALF = np.array([0.1475, 0.13])  # footprint with its padding
BODY = np.array([0.1275, 0.110])
LEGS, PERSON = 0.18, 0.25  # what the LiDAR sees of a person, and their body, radius in metres
# Speed limits of the robot, forward, sideways and turning: the velocity smoother of nav2_mecanum.yaml.
_SMOOTHER = yaml.safe_load((PKG.parent / "dynamuhsim_navigation/config/nav2_mecanum.yaml").read_text())["velocity_smoother"]["ros__parameters"]
FASTEST, SLOWEST = np.array(_SMOOTHER["max_velocity"]), np.array(_SMOOTHER["min_velocity"])
T0 = 1_800_000_000 * NS
# What Nav2 does around MPPI. december is the state of 30 December 2026: cells of the saved map under the robot stay lethal, the
# controller gives up after 0.5 s without a free trajectory, and the drive ends as failed after 6 recoveries.
NAV = {"robot": {"clear": True, "tolerance": 2.0, "limit": 20, "steps": ("backup", "clear", "wait"), "wait": 2.0},
       "december": {"clear": False, "tolerance": 0.5, "limit": 6, "steps": ("backup", "clear", "wait", "spin"), "wait": 3.0}}
DRIFT = 0.05  # metres, deviation of the localisation. Cells of the saved map move in the local costmap by it
SWAY = 0.0  # metres, see --sway
NEAR = 0.6  # metres, see --near


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


class Person:
    """Walks along way points at speed. manner: 'blind' never reacts, 'polite' keeps away from the robot,
    'waits' stops face to face with it until the robot has cleared the way, 'stands' until `leaves` seconds.
    'flow' walks in a crowd: keeps its lane and only steps around a robot right in front of it. bothered counts the
    seconds in which it had to.
    'meets' walks along x towards the robot, as people do in a narrow corridor. lane: the y it moves to from 3.5 m away, None to
    walk on. gap: it stops for good this close to the robot. opens: (seconds, y), so long after stopping it steps aside to y."""

    def __init__(self, way, speed=1.0, manner="polite", begins=0.0, leaves=np.inf, lane=None, gap=0.0, opens=None):
        self.way = [np.asarray(p, float) for p in way]
        self.xy, self.v = self.way.pop(0).copy(), np.zeros(2)
        self.speed, self.manner, self.begins, self.leaves = speed, manner, begins, leaves
        self.bothered = 0.0
        self.lane, self.gap, self.opens, self.stopped = lane, gap, opens, None

    def step(self, t, robot, others, world):
        wanted = np.zeros(2)
        if self.way and t >= (self.leaves if self.manner == "stands" else self.begins):
            ahead = self.way[0] - self.xy
            distance = np.linalg.norm(ahead)
            if distance < 0.15:
                self.way.pop(0)
                if self.manner == "flow" and not self.way:
                    self.xy, self.v = np.array([-50.0, -50.0]), np.zeros(2)  # out of the scene
                    return
            else:
                ahead /= distance
                wanted = ahead * self.speed
                to = robot - self.xy
                front, side = to @ ahead, abs(to @ [-ahead[1], ahead[0]])
                if self.manner == "waits" and 0 < front < 1.1 and side < PERSON + 0.25:
                    wanted = np.zeros(2)
                elif self.manner in ("polite", "stands") and np.linalg.norm(to) < 1.3:
                    wanted = wanted - to / np.linalg.norm(to) * 1.2 * (1.3 - np.linalg.norm(to))
                elif self.manner == "flow" and -0.2 < front < 1.0 and side < PERSON + 0.30:
                    self.bothered += DT
                    left = np.array([-ahead[1], ahead[0]])
                    away = -np.sign(to @ left) or 1.0
                    wanted = ahead * self.speed * (0.25 if front < 0.6 else 0.6) + left * away * 0.7
                elif self.manner == "meets" and (front > 0 or self.stopped is not None):
                    if self.stopped is None and front < self.gap:
                        self.stopped = t
                    if self.stopped is not None:
                        opened = self.opens and t - self.stopped > self.opens[0]
                        wanted = np.array([0.0, np.clip(1.5 * (self.opens[1] - self.xy[1]), -0.5, 0.5)]) if opened else np.zeros(2)
                    elif self.lane is not None and front < 3.5:
                        wanted = wanted * 0.8 + [0.0, np.clip(1.5 * (self.lane - self.xy[1]), -0.5, 0.5)]
        if self.manner != "blind" or self.way:
            for o in others:
                gap = self.xy - o.xy
                d = max(np.linalg.norm(gap), 1e-3)
                if d < 0.6 and wanted.any():
                    wanted = wanted + gap / d * 1.5 * (0.6 - d)
        size = np.linalg.norm(wanted)
        wanted *= min(1, 1.3 * self.speed / max(size, 1e-6))
        change = wanted - self.v
        self.v = self.v + change * min(1, 2.5 * DT / max(np.linalg.norm(change), 1e-6))
        new = self.xy + self.v * DT
        if self.manner != "blind" and world.distance(new) < PERSON:  # slides along a wall
            for axis in (0, 1):
                part = self.xy + np.eye(2)[axis] * self.v * DT
                if world.distance(part) >= PERSON:
                    self.xy = part
            return
        self.xy = new


class World:
    """Static map of size (x, y) metres from (0, 0). walls are in the map, boxes only the LiDAR sees. Both: x0, y0, x1, y1.

    ghosts: single cells (x, y) that mapping left in the map where nothing stands, such as the legs of a passer-by."""

    def __init__(self, size, walls=(), boxes=(), ghosts=()):
        self.shape = np.round(np.array(size)[::-1] / RES).astype(int)
        self.map, self.real = np.zeros(self.shape, bool), np.zeros(self.shape, bool)
        for grid, items in ((self.map, walls), (self.real, [*walls, *boxes])):
            for x0, y0, x1, y1 in items:
                a = np.round(np.array([y0, x0, y1, x1]) / RES).astype(int)
                grid[max(a[0], 0):max(a[2], a[0] + 1), max(a[1], 0):max(a[3], a[1] + 1)] = True
            grid[[0, -1]] = grid[:, [0, -1]] = True
        for x, y in ghosts:
            self.map[int(y / RES), int(x / RES)] = True
        self.away = distance_transform_edt(~self.real) * RES

    def cell(self, xy):
        i = np.floor(np.asarray(xy) / RES).astype(int)
        return np.clip(i[..., 1], 0, self.shape[0] - 1), np.clip(i[..., 0], 0, self.shape[1] - 1)

    def distance(self, xy):
        return self.away[self.cell(xy)]

    def scan(self, xy, people, rays=500):
        """End points of the rays that hit something within 6 m, and what a ray crossed before that."""
        angle = np.arange(rays) * 2 * np.pi / rays
        ways = np.stack([np.cos(angle), np.sin(angle)], 1)
        reach = np.full(rays, 6.0)
        d = np.zeros(rays)
        for _ in range(60):  # sphere tracing in the distance field
            free = self.distance(xy + d[:, None] * ways)
            moving = (free > RES) & (d < 6)
            if not moving.any():
                break
            d = np.where(moving, d + np.maximum(free - RES, RES / 2), d)
        reach = np.minimum(reach, d)
        for p in people:
            to = p.xy - xy
            along = ways @ to
            off = to @ to - along**2
            hit = (along > 0) & (off < LEGS**2)
            reach = np.where(hit, np.minimum(reach, along - np.sqrt(np.maximum(LEGS**2 - off, 0))), reach)
        return ways, reach

    def seen(self, xy, person):
        to = person - xy
        d = np.linalg.norm(to)
        steps = np.arange(0.1, d, 0.06)
        return d < 6 and (self.distance(xy + steps[:, None] * to / d) > RES).all()


def inflated(lethal):
    """Obstacle and inflation layer of nav2_mecanum.yaml: scaling 8, radius 0.22, inscribed radius 0.13."""
    d = distance_transform_edt(~lethal) * RES if lethal.any() else np.full(lethal.shape, 9.0)
    cost = np.where(d <= 0.13, 253, np.where(d <= 0.22, 252 * np.exp(-8.0 * (d - 0.13)), 0)).astype(np.uint8)
    cost[lethal] = 254
    return cost


def outline(half, step=0.015):
    x, y = (np.linspace(-h, h, int(np.ceil(2 * h / step)) + 1) for h in half)
    return np.concatenate([np.stack([x, np.full_like(x, s * half[1])], 1) for s in (-1, 1)] + [np.stack([np.full_like(y, s * half[0]), y], 1) for s in (-1, 1)])


EDGE, REAL_EDGE = outline(HALF), outline(BODY)


def route(cost, start, goal):
    """Cheapest way on the costmap at 6 cm, 8 neighbours, as NavFn: lethal and inscribed cells are closed."""
    c = cost[:cost.shape[0] // 2 * 2, :cost.shape[1] // 2 * 2]
    c = c.reshape(c.shape[0] // 2, 2, -1, 2).max((1, 3)).astype(float)
    h, w = c.shape
    step = 2 * RES
    a, b = (tuple(np.clip((np.asarray(p)[::-1] / step).astype(int), 0, [h - 1, w - 1])) for p in (start, goal))
    c[max(a[0] - 2, 0):a[0] + 3, max(a[1] - 2, 0):a[1] + 3] = np.minimum(c[max(a[0] - 2, 0):a[0] + 3, max(a[1] - 2, 0):a[1] + 3], 200)
    if c[b] >= 253:
        return None
    index, rows, cols, values = np.arange(h * w).reshape(h, w), [], [], []
    for dy, dx, length in ((0, 1, 1), (1, 0, 1), (1, 1, 2**.5), (1, -1, 2**.5)):
        y, x = slice(0, h - dy), (slice(0, w - dx) if dx >= 0 else slice(-dx, w))
        y2, x2 = slice(dy, h), (slice(dx, w) if dx >= 0 else slice(0, w + dx))
        ok = (c[y, x] < 253) & (c[y2, x2] < 253)
        price = length * (50 + 0.8 * (c[y, x] + c[y2, x2]) / 2)
        rows.append(index[y, x][ok]), cols.append(index[y2, x2][ok]), values.append(price[ok])
    graph = coo_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(cols))), shape=(h * w, h * w)).tocsr()
    source, target = index[b], index[a]
    distance, before = dijkstra(graph, directed=False, indices=source, return_predecessors=True)
    if not np.isfinite(distance[target]):
        return None
    way = [target]
    while way[-1] != source:
        way.append(before[way[-1]])
    points = (np.stack([np.array(way) % w, np.array(way) // w], 1) + 0.5) * step
    points[0], points[-1] = start, goal
    for _ in range(12):  # like SimpleSmoother, it takes the steps of the cells out
        points[1:-1] = 0.5 * points[1:-1] + 0.25 * (points[:-2] + points[2:])
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    at = np.r_[np.arange(0, length[-1], RES), length[-1]]
    return np.stack([np.interp(at, length, points[:, i]) for i in (0, 1)], 1)


class Forecaster:
    """The histories, networks, memory and messages of the node, behind a fusion that follows everybody it can see.

    As on the robot somebody is confirmed after three measurements and gets a new ID after 1.2 s without one.
    """

    def __init__(self, models, profile, memory_s=0.0):
        from stgcnn_core import PROFILES, DualPredictor, JointPredictor

        backend = os.environ.get("SOCIAL_BACKEND", "tensorrt")
        self.predict = JointPredictor(models, backend) if profile == "jmid" else DualPredictor(models, backend, PROFILES[profile])
        self.memory_s = memory_s
        self.reset()

    def reset(self):
        from memory import Memory
        from tracking import FusedHistories

        self.tracks, self.count, self.histories = {}, 0, FusedHistories()
        self.memory = Memory(round(self.memory_s * NS)) if self.memory_s else None

    def fused(self, stamp, measured):
        from tracking import FusedPerson

        for key, xy in measured.items():
            track = self.tracks.get(key)
            if track is None:
                self.count += 1
                track = self.tracks[key] = [self.count, []]
            track[1].append((stamp, np.asarray(xy, float)))
            del track[1][:-6]
        out = []
        for key, (number, samples) in list(self.tracks.items()):
            last, xy = samples[-1]
            if stamp - last > (1.2 if len(samples) >= 3 else 0.4) * NS:
                del self.tracks[key]
            elif len(samples) >= 3:
                t = np.array([(s - last) * 1e-9 for s, _ in samples])
                p = np.array([q for _, q in samples])
                off = t - t.mean()
                v = off @ (p - p.mean(0)) / (off @ off)
                deviation = max(0.15, 0.03 / np.sqrt(off @ off))
                out.append(FusedPerson(id=number, xy=tuple(xy + v * (stamp - last) * 1e-9), velocity=tuple(v), tracking_state=1,
                                       covariance=tuple(np.diag([.05**2, .05**2, deviation**2, deviation**2]).ravel()),
                                       lidar_stamp=last, camera_stamp=None))
        return out

    def __call__(self, stamp, measured, origin, ways, reach):
        """measured: ID -> xy. origin: of the robot. ways, reach: the scan. Returns the serialized grid."""
        from rclpy.serialization import serialize_message
        from stgcnn_core import DUAL, SAMPLES, raster
        from stgcnn_node import dual_forecast, grid_message, remembered
        from std_msgs.msg import Header

        people, origin = self.fused(stamp, measured), np.asarray(origin, float)
        if self.memory:
            self.memory.scan(stamp, origin, np.arctan2(ways[:, 1], ways[:, 0]), np.where(reach > 5.99, np.inf, reach))
            people = self.memory.back(stamp, people, self.histories)
        ready, warm = self.histories.step(stamp, origin, people)
        new = {str(p.id): p for p in people if str(p.id) in warm}
        starts = {k: v for k, p in new.items() if (v := p.start_velocity(0.35)) is not None}
        spreads = {k: new[k].spread(np.arange(SAMPLES) * 0.1) for k in starts}
        paths, covs, _, messages = dual_forecast(self.predict, self.histories, stamp, ready, warm, starts, spreads)
        if self.memory:
            self.memory.learn(stamp, messages, self.histories)
            more = remembered(self.memory.missing(stamp, origin, warm | {k: h[-1] for k, h in ready.items()}, self.histories))
            paths, covs, messages = [*paths, *more[0]], [*covs, *more[1]], [*messages, *more[3]]
        corner, costs, _ = raster(origin, np.reshape(paths, (-1, 13, 2)), np.reshape(covs, (-1, 13, 2, 2)), with_mask=False)
        header = Header(frame_id="odom")
        header.stamp.sec, header.stamp.nanosec = divmod(int(stamp), NS)
        grid = grid_message(header, corner, costs, DUAL.step_ns)
        grid.forecasts = messages
        return serialize_message(grid)


class Controller:
    HEAD = struct.Struct("<q10d4i")

    def __init__(self, program, folder, name, extra, log):
        import yaml
        from check_optimizer import critic_parameters

        path = Path(folder) / f"{name}.yaml"
        critic_parameters(path, True, "predictive", 8.0, True, "/world/grid")
        params = yaml.safe_load(path.read_text())
        params["v3_probe"]["ros__parameters"]["FollowPath"]["SocialGridCritic"].update(extra)
        path.write_text(yaml.safe_dump(params))
        self.process = subprocess.Popen([str(program), "--live", "--ros-args", "--params-file", str(path), "--log-level", "fatal"],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log)

    def ask(self, *head, path=None, cells=b"", grid=b"", seed=0):
        path = np.zeros((0, 2)) if path is None else np.ascontiguousarray(path, float)
        p = self.process
        p.stdin.write(self.HEAD.pack(*head, len(path), len(cells), len(grid), seed) + path.tobytes() + cells + grid)
        p.stdin.flush()
        line = p.stdout.readline().decode().split()
        if not line:
            raise RuntimeError(f"optimizer_probe stopped, exit {p.wait(5)}")
        return line

    def restart(self, seed):
        self.ask(0, *[0.0] * 10, seed=seed)

    def close(self):
        self.process.stdin.close()
        self.process.wait(20)


def suite(seed):
    """Places where a robot gets stuck. y is up, the robot starts on the left and goes right."""
    rng = np.random.default_rng(seed)
    u = lambda a, b: float(rng.uniform(a, b))  # noqa: E731
    corridor = lambda width, length=9.0: [(0, 0, length, 2 - width / 2), (0, 2 + width / 2, length, 4)]  # noqa: E731
    side = rng.choice([-1, 1])
    yield "standing", World((9, 4), corridor(2.0)), [Person([(4.0, 2 + u(-.1, .1))], manner="stands")], (1, 2), (8, 2)
    yield "standing_aside", World((9, 4), corridor(1.5)), [Person([(4.0, 2 + side * u(.35, .45))], manner="stands")], (1, 2), (8, 2)
    yield "head_on", World((9, 4), corridor(u(1.7, 2.0))), [Person([(7.5, 2 + u(-.1, .1)), (0.4, 2 + u(-.1, .1))], u(.8, 1.1), "waits")], (1, 2), (8, 2)
    yield "group", World((9, 6), []), [Person([(4.3, 3 + s * .5 + u(-.05, .05))], manner="stands") for s in (-1, 1)], (1, 3), (8, 3)
    door = [(4.0, 0, 4.15, 1.55), (4.0, 2.45, 4.15, 4)]
    yield "doorway", World((9, 4), door), [Person([(4.1, 2.0), (7.5, 2 + side * 1.4)], .9, "stands", leaves=u(9, 13))], (1.5, 2), (7.5, 2)
    yield "box", World((9, 4), corridor(2.4), [(4.0, 2 + side * .25 - .45, 4.4, 2 + side * .25 + .45)]), [], (1, 2), (8, 2)
    # Nothing is right here but to stand: the way is closed for the first 20 s.
    yield "closed", World((9, 4), corridor(1.1)), [Person([(4.0, 2.0), (8.6, 2.0)], .9, "stands", leaves=20)], (1, 2), (7.5, 2)
    # Somebody comes up from behind and stops there while the way ahead is taken: stepping back would hit them.
    yield "behind", World((9, 4), corridor(1.5)), [Person([(4.0, 2.0), (8.5, 2.0)], .9, "stands", leaves=u(14, 18)),
                                                    Person([(0.4, 2.0), (3.2 - u(.55, .7), 2.0)], .7, "blind", begins=3)], (1.2, 2), (7.5, 2)
    crowd = [Person([(u(3, 7), 0.4 if i % 2 else 5.6), (u(3, 7), 5.6 if i % 2 else 0.4)], u(.7, 1.2), begins=u(0, 5)) for i in range(5)]
    # 12 people at once, for whom a polite robot stands at the side until they are through.
    # stream: they keep to one side and leave 1.1 m. packed: across the whole corridor but for 0.6 m. across: at a junction.
    for name, free in (("stream", 1.1), ("packed", 0.6)):
        width, people = 3.2, []
        for i in range(12):
            lane = -width / 2 + 0.35 + (i % 3 + .5) / 3 * (width - free - 0.35)
            start = 7.0 + 1.0 * (i // 3) + u(-.25, .25)
            y = lambda: 3 + side * (lane + u(-.1, .1))  # noqa: E731,B023
            people.append(Person([(start, y()), (0.5, y())], u(.8, 1.1), "flow"))
        yield name, World((13, 6), [(0, 0, 13, 3 - width / 2), (0, 3 + width / 2, 13, 6)]), people, (1.5, 3), (11, 3)
    people = [Person([(4.6 + .6 * (i % 3) + u(-.1, .1), 6.6 + .9 * (i // 3) + u(-.2, .2)), (4.6 + .6 * (i % 3) + u(-.1, .1), 0.5)], u(.8, 1.1), "flow")
              for i in range(12)]
    yield "across", World((11, 11), []), people, (2.6, 3), (9, 3)
    yield "crossing", World((9, 6), []), crowd, (1, 3), (8, 3)
    # Seen, then hidden by a panel for 1 to 2.5 s, and never looking at the robot. They come out on the way of the robot,
    # stop there, or turn round. pillars: five people cross between three pillars.
    for name in ("hidden_cross", "hidden_stop", "hidden_turn"):
        meet, speed, hidden, ahead = u(6.0, 8.0), u(.8, 1.3), u(1.0, 2.5), u(1.0, 1.5)
        cross, angle = np.array([1 + .45 * meet, 3.0]), side * np.pi / 2 + u(-.5, .5)
        at = lambda t: cross + (meet - t) * speed * np.array([np.cos(angle), np.sin(angle)])  # noqa: E731,B023
        begin, end = meet - ahead - hidden, meet - ahead
        ends = [(1 - .6) * np.array([1 + .45 * t, 3.0]) + .6 * at(t) for t in (begin, end)]
        n = max(int(np.linalg.norm(ends[1] - ends[0]) / .08), 2)
        panel = [(*(q - .05), *(q + .05)) for q in ends[0] + np.linspace(-.05, 1.05, n)[:, None] * (ends[1] - ends[0])]
        way = {"hidden_cross": [at(0), at(meet + 3)], "hidden_stop": [at(0), at((begin + end) / 2)],
               "hidden_turn": [at(0), at((begin + end) / 2), at(0)]}[name]
        yield name, World((11, 16), [tuple(v + 5 * (i % 2) for i, v in enumerate(p)) for p in panel]), [
            Person([q + [0, 5] for q in way], speed, "blind")], (1, 8), (9, 8)
    # Two people in the corridor of the demo, 2.3 m wide.
    hall, a, b = corridor(2.3), u(.30, .50), u(.30, .50)
    yield "two_stagger", World((9, 4), hall), [Person([(3.8, 2 + side * a)], manner="stands"), Person([(5.0, 2 - side * b)], manner="stands")], (1, 2), (8, 2)
    yield "two_beside", World((9, 4), hall), [Person([(4.2, 2 + side * u(-.05, .15))], manner="stands"), Person([(4.2, 2 + side * u(.55, .75))], manner="stands")], (1, 2), (8, 2)
    yield "stand_walk", World((9, 4), hall), [Person([(4.0, 2 + side * u(.0, .2))], manner="stands"),
                                              Person([(8.0, 2 - side * u(.3, .6)), (0.4, 2 - side * u(.3, .6))], u(.8, 1.1))], (1, 2), (8, 2)
    yield "two_walk", World((9, 4), hall), [Person([(7.5 + d, 2 + s * u(.25, .45)), (0.4, 2 + s * u(.25, .45))], u(.8, 1.0)) for s, d in ((1, 0), (-1, .4))], (1, 2), (8, 2)
    # Specks of the saved map around somebody who stands there, as on 30 December: the robot goes round them and meets a speck.
    specks = [(u(2.5, 6.5), u(1.0, 3.0)) for _ in range(14)]
    yield "ghosts", World((9, 4), hall, ghosts=specks), [Person([(4.0, 2 + side * u(.0, .2))], manner="stands")], (1, 2), (8, 2)
    pillars = [(x - .2, y - .2, x + .2, y + .2) for x, y in ((3.2, 3 + side * 1.1), (4.8, 3 - side * 1.1), (6.2, 3 + side * 1.0))]
    yield "pillars", World((9, 6), pillars), [Person([(u(3, 7), 0.4 if i % 2 else 5.6), (u(3, 7), 5.6 if i % 2 else 0.4)],
                                                     u(.7, 1.2), "blind", begins=u(0, 5)) for i in range(5)], (1, 3), (8, 3)
    yield from meetings(seed)


def meetings(seed):
    """One or two people face to face with the robot in the corridor of the demo, 1.77 m wide (median of map e2_tang2)."""
    rng = np.random.default_rng(1000 + seed)
    u, side = lambda a, b: float(rng.uniform(a, b)), rng.choice([-1, 1])  # noqa: E731
    hall, start, goal = World((11, 4), [(0, 0, 11, 2 - .885), (0, 2 + .885, 11, 4)]), (1, 2), (7.5, 2)

    def meets(x, y, **more):
        return Person([(x, 2 + y), (0.4, 2 + y)], u(.7, 1.1), "meets", **more)
    yield "one_stands", hall, [Person([(4.0, 2 + u(-.15, .15))], manner="stands")], start, goal
    yield "one_stops", hall, [meets(9, u(-.2, .2), gap=u(1.0, 2.2))], start, goal
    yield "one_yields", hall, [meets(9, u(-.15, .15), lane=2 + side * u(.40, .55))], start, goal
    yield "one_yields_stops", hall, [meets(9, u(-.15, .15), lane=2 + side * u(.35, .55), gap=u(1.0, 1.8))], start, goal
    yield "two_stop", hall, [meets(9, side * u(.2, .4), gap=u(1.0, 1.8)), meets(10.3, -side * u(.2, .4), gap=u(2.6, 3.4))], start, goal
    yield "two_stop_file", hall, [meets(9, side * u(.2, .5), gap=u(1.0, 1.8)), meets(9.9, side * u(.2, .5), gap=u(2.0, 2.6))], start, goal
    yield "two_yield", hall, [meets(9, side * .35, lane=2 + side * u(.45, .58)), meets(9.2, -side * .3, lane=2 + side * u(.45, .58))], start, goal
    # Shoulder to shoulder there is no way through. The robot has to stay calm until they let it pass.
    yield "two_block", hall, [meets(9, side * u(.30, .36), gap=1.5), meets(9.05, -side * u(.30, .36), gap=1.55, opens=(u(8, 14), 2 + side * .55))], start, goal


def drive(controller, forecaster, scene, seed, nav=NAV["robot"], limit=45.0):
    name, world, people, start, goal = scene
    controller.restart(seed)
    if forecaster:
        forecaster.reset()
    rng = np.random.default_rng(seed)
    goal = np.array(goal, float)
    pose, sent = np.array([*start, 0.0][:3], float), np.zeros(3)  # commanded by MPPI and sent after smoother and monitor
    smooth = np.zeros(3)
    marked = np.zeros(world.shape, bool)
    points, late, path, cells, origin, pending = np.zeros((0, 2)), None, None, b"", np.zeros(2), []
    shift, gave_up = np.zeros(2), False
    drift = np.zeros((len(people), 2))  # of the measured positions: people sway, and the camera box moves on them
    recovery, recoveries, anchor, failing, wait_plan = None, 0, (0.0, pose.copy()), 0, 0.0
    log = {k: [] for k in ("pose", "speed", "people", "action", "escape", "stuck", "ms", "gap_wall", "gap_person")}
    hits_wall = hits_person = 0
    touching = [False, False]
    arrived = None
    cost = None
    for k in range(int(limit / DT)):
        now, t = T0 + k * round(DT * NS), k * DT
        for i, p in enumerate(people):
            p.step(t, pose[:2], people[:i] + people[i + 1:], world)
        turn = rotation(pose[2])
        if k % 2 == 0:  # the scan of the previous turn is here now, 0.1 s late
            if late is not None:
                points, ways, reach, at = late
                # Clearing along the rays, then marking.
                r = np.arange(0.12, 6, RES / 1.5)
                ij = world.cell(at + r[:, None, None] * ways)
                clear = r[:, None] < reach - RES
                marked[ij[0][clear], ij[1][clear]] = False
                near = points[np.linalg.norm(points - at, axis=1) < 5]
                marked[world.cell(near)] = True
            ways, reach = world.scan(pose[:2], people)
            hit = reach < 5.99
            reach = np.where(hit, reach + rng.normal(0, 0.01, len(reach)), reach)
            late = pose[:2] + reach[hit, None] * ways[hit], ways, reach, pose[:2].copy()
        cells = b""
        if k % 4 == 0:  # local costmap 5 Hz
            c = np.floor((pose[:2] - 1.5) / RES).astype(int)
            origin = c * RES
            window = np.ones((100, 100), bool)
            y0, x0 = max(c[1], 0), max(c[0], 0)
            y1, x1 = min(c[1] + 100, world.shape[0]), min(c[0] + 100, world.shape[1])
            window[:] = False
            # Static and obstacle layer. AMCL corrects its pose while the robot moves.
            if np.linalg.norm(sent[:2]) > 0.05:
                shift += -0.05 * shift + rng.normal(0, 0.31 * DRIFT, 2)
            saved = np.roll(world.map, np.round(shift[::-1] / RES).astype(int), (0, 1))
            window[y0 - c[1]:y1 - c[1], x0 - c[0]:x1 - c[0]] = saved[y0:y1, x0:x1]
            if nav["clear"]:  # traversability_layer.cpp
                j, i = np.mgrid[0:100, 0:100]
                inside = np.abs((np.stack([i + .5, j + .5], -1) * RES + origin - pose[:2]) @ turn) <= HALF + RES / 2
                window[inside.all(-1)] = False
            window[y0 - c[1]:y1 - c[1], x0 - c[0]:x1 - c[0]] |= marked[y0:y1, x0:x1]
            cost = inflated(window)
            cells = cost.tobytes()
        if k % 20 == 0 and recovery is None:  # route 1 Hz
            path = route(inflated(world.map | marked), pose[:2], goal)
            if path is None:
                recovery = "next"
        if k % 2 == 0:
            measured = {}
            drift += -0.2 * drift + rng.normal(0, 0.6 * SWAY, drift.shape)  # correlated over 0.5 s, deviation SWAY
            for i, p in enumerate(people):
                to = (p.xy - pose[:2]) @ turn
                if (abs(np.arctan2(to[1], to[0])) < 0.575 and to[0] > NEAR or np.linalg.norm(p.v) > 0.3) and world.seen(pose[:2], p.xy):
                    measured[i + 1] = p.xy + drift[i] + rng.normal(0, 0.03, 2)
            if forecaster:
                pending.append((now + 120_000_000, forecaster(now, measured, pose[:2], ways, reach)))
        grid = b""
        while pending and pending[0][0] <= now:
            grid = pending.pop(0)[1]
        free = lambda q, edge=EDGE: (cost[tuple(np.clip(np.floor((q[:2] + edge @ rotation(q[2]).T - origin) / RES).astype(int), 0, 99).T[::-1])] < 254).all()  # noqa: E731,B023
        action = escape = "-"
        ms = stuck = 0.0
        command = np.zeros(3)
        if recovery is None:
            # From the nearest pose on, as PathHandler cuts it.
            i = int(np.argmin(np.linalg.norm(path - pose[:2], axis=1)))
            answer = controller.ask(now, *pose, *sent, *goal, *origin, path=path[i:i + 50], cells=cells, grid=grid)
            if answer[0] == "FAIL":
                failing += 1
                action = "FAIL"
                if failing * DT > nav["tolerance"]:
                    recovery = "next"
            else:
                failing = 0
                command = np.array(answer[:3], float)
                ms, action, escape, stuck = float(answer[3]), answer[4], answer[5], float(answer[6])
            moved = np.linalg.norm(pose[:2] - anchor[1][:2]) > 0.25 or abs((pose[2] - anchor[1][2] + np.pi) % (2 * np.pi) - np.pi) > 0.25
            if moved:
                anchor = (t, pose.copy())
            elif t - anchor[0] > 8:
                recovery = "next"
        if recovery is not None:
            if recovery == "next":
                if recoveries >= nav["limit"]:
                    gave_up = True
                    break
                kind = nav["steps"][recoveries % len(nav["steps"])]
                recoveries += 1
                recovery = [kind, t, pose.copy()]
            kind, begun, there = recovery
            action = kind.upper()
            done = False
            if kind == "backup":
                ahead = [pose + np.r_[turn @ [-0.15 * s, 0], 0] for s in (0.5, 1.0, 1.5, 2.0)]
                left = 0.30 - np.linalg.norm(pose[:2] - there[:2])
                done = left <= 0.01 or t - begun > 10 or not all(free(q) for q in ahead if np.linalg.norm(q[:2] - pose[:2]) <= left + 0.03)
                command = np.zeros(3) if done else np.array([-0.15, 0, 0])
            elif kind == "clear":
                marked[:] = False
                done = t - begun > 0.2
            elif kind == "wait":
                done = t - begun > nav["wait"]
            else:
                turned = abs((pose[2] - there[2] + np.pi) % (2 * np.pi) - np.pi)
                ahead = [pose + [0, 0, a] for a in (0.2, 0.4, 0.6)]
                done = turned > 1.5 or t - begun > 5 or not all(free(q) for q in ahead)
                command = np.zeros(3) if done else np.array([0, 0, 0.8])
            if done:
                recovery, failing, anchor = None, 0, (t, pose.copy())
                path = route(inflated(world.map | marked), pose[:2], goal)
                if path is None:
                    recovery = "next"
        command = np.clip(command, SLOWEST, FASTEST)
        smooth = smooth + np.clip(command - smooth, -DT * np.array([1.5, 1.2, 2.4]), DT * np.array([1.5, 1.2, 2.4]))
        scale, q = 1.0, pose.copy()
        for i in range(4):  # collision_monitor
            inside = np.abs((points - q[:2]) @ rotation(q[2])) < HALF if len(points) else np.zeros((0, 2), bool)
            if inside.all(1).sum() >= 8:
                scale = 0.1 * i / 0.35
                break
            q = q + np.r_[rotation(q[2]) @ smooth[:2], smooth[2]] * 0.1
        out = smooth * scale
        new = pose + np.r_[rotation(pose[2] + out[2] * DT / 2) @ out[:2], out[2]] * DT
        sent = smooth.copy()
        # The truth, with the real body: a wall holds the robot, a person is touched.
        gap_wall = float(world.distance(new[:2] + REAL_EDGE @ rotation(new[2]).T).min())
        gap = [np.linalg.norm(np.maximum(np.abs((p.xy - new[:2]) @ rotation(new[2])) - BODY, 0)) - PERSON for p in people]
        gap_person = float(min(gap, default=9.0))
        hit = gap_wall < RES * 0.75
        if hit:
            new = pose
        moving = np.linalg.norm(out[:2]) > 0.05
        hits_wall += hit and not touching[0]
        touch = gap_person < 0 and moving
        hits_person += touch and not touching[1]
        touching = [hit, touch or (touching[1] and gap_person < 0.03)]
        pose = new
        for key, value in (("pose", pose.copy()), ("speed", out), ("people", np.array([p.xy for p in people]).reshape(-1, 2)), ("action", action),
                           ("escape", escape), ("stuck", stuck), ("ms", ms), ("gap_wall", gap_wall), ("gap_person", gap_person)):
            log[key].append(value)
        if np.linalg.norm(goal - pose[:2]) < 0.20:
            arrived = t
            break
    log = {k: np.array(v) for k, v in log.items()}
    # Longest time within 10 cm, over the whole drive.
    longest, first = 0, 0
    xy = log["pose"][:, :2]
    for i in range(len(xy)):
        while np.linalg.norm(xy[i] - xy[first]) > 0.10:
            first += 1
        longest = max(longest, i - first)
    return {"scene": name, "seed": seed, "arrived": arrived, "limit": limit, "recoveries": recoveries, "gave_up": gave_up, "hits_wall": hits_wall,
            "hits_person": hits_person, "bothered_s": sum(p.bothered for p in people), "still_s": longest * DT, "log": log}


def run(args):
    global SWAY, NEAR
    SWAY, NEAR = args.sway, args.near
    settings = json.loads(args.settings.read_text())
    k, n = map(int, args.shard.split("/"))
    os.environ.update(ROS_DOMAIN_ID=str(args.domain + k), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    names = [s[0] for s in suite(0)]
    wanted = [(name, seed) for seed in range(args.first, args.first + args.seeds) for name in names if not args.only or name in args.only.split(",")][k::n]
    rows, forecasters = [], {}
    with tempfile.TemporaryDirectory() as folder, open(f"{args.out}-{k}.log", "wb") as log:
        for i, (label, extra) in enumerate(settings.items()):
            extra = dict(extra)
            profile, memory_s, nav = extra.pop("profile", "jmid"), extra.pop("memory", 0.0), NAV[extra.pop("nav", "robot")]
            if profile != "none":
                forecaster = forecasters.get(profile) or forecasters.setdefault(profile, Forecaster(args.models, profile))
                forecaster.memory_s = memory_s
            controller = Controller(args.program, folder, i, extra, log)
            for name, seed in wanted:
                scene = next(s for s in suite(seed) if s[0] == name)
                rows.append({"configuration": label, **drive(controller, forecaster if profile != "none" else None, scene, seed, nav)})
            controller.close()
    with open(f"{args.out}-{k}.pkl", "wb") as handle:
        pickle.dump(rows, handle)
    print("ok", k, len(rows))


def show(pattern, detail=False):
    rows = [r for file in sorted(glob.glob(pattern)) for r in pickle.load(open(file, "rb"))]
    names = list(dict.fromkeys(r["configuration"] for r in rows))
    scenes = [s[0] for s in suite(0) if any(r["scene"] == s[0] for r in rows)]
    print(f"{'':26s}{'n':>4s} arrived  time s  still s  recoveries  wall hits  person hits  least gap to a person, cm  bothered s  ms p50/p95/max")
    for c in names:
        for scene in ([None] + scenes if detail else [None]):
            mine = [r for r in rows if r["configuration"] == c and scene in (None, r["scene"])]
            time_ = np.mean([r["arrived"] if r["arrived"] is not None else r["limit"] for r in mine])
            ms = np.concatenate([r["log"]["ms"] for r in mine])
            ms = ms[ms > 0]
            gap = np.median([r["log"]["gap_person"].min() for r in mine])
            print(f"{('  ' + scene) if scene else c:26s}{len(mine):4d} {100 * np.mean([r['arrived'] is not None for r in mine]):5.0f} % {time_:7.1f} "
                  f"{np.mean([r['still_s'] for r in mine]):8.1f} {np.mean([r['recoveries'] for r in mine]):11.2f} {sum(r['hits_wall'] for r in mine):10d} "
                  f"{sum(r['hits_person'] for r in mine):12d} {100 * gap:26.0f} {np.mean([r.get('bothered_s', 0) for r in mine]):11.1f}  {np.percentile(ms, 50):.1f}/{np.percentile(ms, 95):.1f}/{ms.max():.1f}")
        moves = [e for r in rows if r["configuration"] == c for e, before in zip(r["log"]["escape"], np.r_[["-"], r["log"]["escape"][:-1]]) if e != before and e != "-"]
        if moves:
            print("   ways out:", ", ".join(f"{k} {v}" for k, v in sorted(zip(*np.unique(moves, return_counts=True)), key=lambda x: -x[1])))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["run", "show"])
    parser.add_argument("out")
    parser.add_argument("settings", type=Path, nargs="?")
    parser.add_argument("--program", type=Path)
    parser.add_argument("--models", type=Path)
    parser.add_argument("--seeds", type=int, default=4)
    parser.add_argument("--first", type=int, default=0)
    parser.add_argument("--only", default="")
    parser.add_argument("--shard", default="0/1")
    parser.add_argument("--domain", type=int, default=71, help="ROS domain of the first shard; runs at the same time need others")
    parser.add_argument("--sway", type=float, default=0.0, help="deviation in m of measured positions that lasts 0.5 s, 0.04 as on the robot")
    parser.add_argument("--near", type=float, default=0.6, help="the camera recognises nobody closer than this, m. It sees only legs there")
    parser.add_argument("--detail", action="store_true")
    args = parser.parse_args()
    if args.command == "show":
        show(args.out, args.detail)
    else:
        begun = time.time()
        run(args)
        print(round(time.time() - begun, 1), "s", file=sys.stderr)
