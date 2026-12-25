"""Synthetic runs in the format of the recorder, to test the evaluation itself. NOT a result about real people.

Point people, a LiDAR tracker like the real one, a camera with the noise model of the fusion, and the real SensorFusion.
"""

import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "dataset")]
from common import CALIBRATION, SCENARIOS, sha256, bag_files, write_json, yaw_of

SECOND = 10**9
START = 1_790_000_000 * SECOND
SPLIT = {"train": ["P01", "P02"], "val": ["P03", "P04"], "test": ["P05", "P06"]}
SESSION = {"val": "S01", "test": "S02"}
SECONDS = 9.0
BASE = (.3, .1, .2)  # robot pose in odom
CAMERA = (.12, 0.0)  # on the robot
FOV, REACH = 1.15 / 2, 7.5


def names(per_scenario):
    out = []
    for split, session in SESSION.items():
        for scenario, (_, count) in SCENARIOS.items():
            if scenario != CALIBRATION:
                for i in range(per_scenario):
                    people = SPLIT[split] if count == 2 else [SPLIT[split][i % 2]]
                    out.append({"split": split, "session": session, "scenario": scenario, "people": people,
                                "run": f"{session}_{scenario}_{'-'.join(people)}_{i + 1:02d}"})
    return out


def person(rng, scenario, number, t):
    """Positions in the robot frame at times t (s). The robot faces +x."""
    speed, heading = np.full(len(t), rng.uniform(.6, 1.3)), np.zeros(len(t))
    side = rng.choice([-1, 1]) * (-1 if number else 1)
    # Late enough to meet a robot that starts 1 to 3 s into the run.
    late = rng.uniform(1.5, 3.0) if scenario == "re_ra" else rng.uniform(2.5, 5.0)
    ramp = np.clip((t - late) / rng.uniform(.4, 1.0), 0, 1)
    if scenario in ("doi_dau", "loi_hep"):
        start, heading[:] = (rng.uniform(5, 7), rng.uniform(-.4, .4) * (.4 if scenario == "loi_hep" else 1)), np.pi
    elif scenario == "re_vao":
        away = rng.choice([-1, 1])  # beside the route at 1.2 m, then a right angle into it
        start = rng.uniform(1.5, 3) - away * speed[0] * late, side * 1.2
        heading = np.where(away > 0, 0, np.pi) - away * side * np.pi / 2 * ramp
    elif scenario == "re_ra":
        start = rng.uniform(1.8, 3) + speed[0] * late, rng.uniform(-.2, .2)
        heading = np.pi + side * np.pi / 2 * ramp
    else:
        start = rng.uniform(1.2, 3.0) + .6 * number, side * speed[0] * (late + .5)
        heading[:] = -side * np.pi / 2 + rng.uniform(-.2, .2)
        if scenario == "dung_giua_duong":
            speed = speed * (1 - ramp)
    velocity = speed[:, None] * np.stack([np.cos(heading), np.sin(heading)], 1)
    return np.asarray(start) + np.cumsum(velocity, 0) * (t[1] - t[0])


class LidarTrack:
    """Constant-velocity filter of object_tracker.cpp for one person."""

    def __init__(self, key, xy, r):
        self.key, self.x, self.hits, self.age, self.missed = key, np.r_[xy, 0, 0], 1, 1, 0
        self.p = np.diag([.15**2, .15**2, 1.2**2, 1.2**2])

    def step(self, dt, z, r):
        f, g = np.eye(4), np.vstack([np.eye(2) * dt**2 / 2, np.eye(2) * dt])
        f[:2, 2:] = np.eye(2) * dt
        self.x, self.p, self.age = f @ self.x, f @ self.p @ f.T + 4 * g @ g.T, self.age + 1
        if z is None:
            self.missed += 1
            return
        k = np.linalg.solve(self.p[:2, :2] + r, self.p[:2]).T
        a = np.eye(4)
        a[:, :2] -= k
        self.x, self.p = self.x + k @ (z - self.x[:2]), a @ self.p @ a.T + k @ r @ k.T
        self.hits, self.missed = self.hits + 1, 0


def stamp(ns):
    from builtin_interfaces.msg import Time
    return Time(sec=int(ns // SECOND), nanosec=int(ns % SECOND))


def transform(ns, parent, child, xyz, quaternion):
    from geometry_msgs.msg import TransformStamped
    tf = TransformStamped()
    tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp(ns), parent, child
    t, q = tf.transform.translation, tf.transform.rotation
    t.x, t.y, t.z = map(float, xyz)
    q.x, q.y, q.z, q.w = map(float, quaternion)
    return tf


def simulate(row, seed, start):
    """All messages of one run except the fused ones, and the true tracks in odom."""
    from dynamuhsim_perception_msgs.msg import HumanDetection, HumanDetectionArray, TrackedObject, TrackedObjectArray
    from fusion import CAMERA as HUMANS, LIDAR
    from tf2_msgs.msg import TFMessage

    rng = np.random.default_rng([seed, *row["run"].encode()])
    fine = np.arange(-1, SECONDS + 1, .005)
    c, s = np.cos(BASE[2]), np.sin(BASE[2])
    to_odom = lambda xy: xy @ np.array([[c, s], [-s, c]]) + BASE[:2]
    local = [person(rng, row["scenario"], i, fine) for i in range(len(row["people"]))]
    hidden = np.full((len(local), 2), 99.0)
    if row["scenario"] == "che_khuat":
        begin = rng.uniform(1.6, 2.6)
        hidden[0] = begin, begin + rng.uniform(.4, .9)
    at = lambda i, t: np.array([np.interp(t, fine, local[i][:, k]) for k in (0, 1)])
    ns = lambda t: start + round(t * SECOND)
    seen = lambda i, t: not hidden[i][0] <= t < hidden[i][1] and .3 < np.linalg.norm(at(i, t)) < REACH
    messages = [(ns(-1), "/tf_static", TFMessage(transforms=[
        transform(ns(-1), "base_footprint", "camera_color_optical_frame", (*CAMERA, .2), (-.5, .5, -.5, .5))]))]
    for t in np.arange(-1, SECONDS + .9, .02):
        messages.append((ns(t) + rng.integers(2, 8) * 10**6, "/tf", TFMessage(transforms=[
            transform(ns(t), "odom", "base_footprint", (*BASE[:2], 0), (0, 0, np.sin(BASE[2] / 2), np.cos(BASE[2] / 2)))])))
    tracks, count, last = {}, 1, None
    for t in np.arange(-.5, SECONDS + .5, .1) + rng.uniform(0, .02):
        r = np.eye(2) * .08**2
        for i in range(len(local)):
            z = to_odom(at(i, t)) + rng.normal(0, .04, 2) if seen(i, t) and rng.random() > .03 else None
            if i in tracks:
                tracks[i].step(t - last, z, r)
                if tracks[i].missed > 8:
                    del tracks[i]
            elif z is not None:
                count += 1
                tracks[i] = LidarTrack(count, z, r)
        last = t
        msg = TrackedObjectArray()
        msg.header.stamp, msg.header.frame_id = stamp(ns(t)), "odom"
        for track in tracks.values():
            if track.hits >= 3 and track.missed == 0:
                o = TrackedObject(id=track.key, tracking_state=1, motion_state=2, radius=.25, confidence=.8,
                                  covariance=track.p.ravel().tolist(), age=track.age, hits=track.hits, missed=track.missed)
                o.position.x, o.position.y, o.velocity.x, o.velocity.y = map(float, track.x)
                msg.objects.append(o)
        messages.append((ns(t) + rng.integers(45, 75) * 10**6, LIDAR, msg))
    for t in np.arange(-.5, SECONDS + .5, 1 / 15) + rng.uniform(0, .02):
        msg = HumanDetectionArray(camera_frame_id="camera_color_optical_frame")
        msg.header.stamp, msg.header.frame_id = stamp(ns(t)), "odom"
        for i in range(len(local)):
            offset = at(i, t) - CAMERA
            depth, bearing = offset[0], np.arctan2(offset[1], offset[0])
            if not seen(i, t) or depth < .4 or abs(bearing) > FOV or rng.random() < .06:
                continue
            distance = np.linalg.norm(offset)
            along, across = .03 + .012 * distance**2, .03 + .015 * distance
            ray = offset / distance
            noisy = at(i, t) + ray * rng.normal(0, along) + np.array([-ray[1], ray[0]]) * rng.normal(0, across)
            d = HumanDetection(class_name="person", class_id=0, confidence=float(rng.uniform(.6, .9)), has_odom_pose=True,
                               depth_m=float(depth), valid_depth_samples=60)
            d.position_odom.x, d.position_odom.y = map(float, to_odom(noisy))
            msg.detections.append(d)
        messages.append((ns(t) + rng.integers(80, 110) * 10**6, HUMANS, msg))
    when = np.arange(0, SECONDS, 1 / 30)
    bias = rng.normal(0, .03, 2)
    truth = {p: [(ns(t), *(to_odom(at(i, t)) + bias + rng.normal(0, .005, 2))) for t in when]
             for i, p in enumerate(row["people"])}
    return messages, truth


def write_run(root, row, seed, program):
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from common import TOPICS
    import fusion

    path = Path(root) / row["session"] / row["run"]
    path.mkdir(parents=True)
    messages, truth = simulate(row, seed, START)
    transforms = [(topic == "/tf_static", tf) for _, topic, msg in messages if topic.startswith("/tf") for tf in msg.transforms]
    sensors = sorted((m for m in messages if m[1] in (fusion.LIDAR, fusion.CAMERA)), key=lambda m: m[0])
    fused = fusion.refuse(program, sensors, transforms, fusion.Disturbance(0, 0, 0, ""))
    messages += [(ns, fusion.FUSED, msg) for ns, msg in fused]
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    for i, topic in enumerate(sorted({m[1] for m in messages})):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=topic, type=TOPICS[topic].kind, serialization_format="cdr"))
    for ns, topic, msg in sorted(messages, key=lambda m: m[0]):
        writer.write(topic, serialize_message(msg), ns)
    del writer
    with open(path / "reference.csv", "w") as handle:
        handle.write("stamp_ns,person,floor_x,floor_y,x,y,std_m\n")
        for person_id, rows in truth.items():
            handle.writelines(f"{t},{person_id},{x:.4f},{y:.4f},{x:.4f},{y:.4f},0.03\n" for t, x, y in rows)
    write_json(path / "run.json", {**row, "synthetic": True, "status": "recorded", "moving": False, "started_ns": START,
                                   "ended_ns": START + round(SECONDS * SECOND), "code": {"commit": "synthetic"}})
    write_json(path / "check.json", {"ok": True, "errors": [], "synthetic": True, "bag_sha256": sha256(*bag_files(path))})


def write(task):
    for row in task["rows"]:
        write_run(task["root"], row, task["seed"], task["fusion"])
