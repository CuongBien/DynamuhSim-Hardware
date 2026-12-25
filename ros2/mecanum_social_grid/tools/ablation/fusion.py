"""Recorded sensor messages through the robot's own SensorFusion again, optionally with noise and lost frames.

Runs inside the ROS environment of workspace.py. Follows sensor_fusion_node.cpp: 35 ms reorder queue, 10 ms timer,
camera field of view from TF, no tentative tracks, stamps through double seconds.
"""

import math
from pathlib import Path
import re
import subprocess
import zlib

import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException
import yaml

LIDAR, CAMERA, FUSED = "/perception/tracked_objects", "/perception/human_detections", "/perception/fused_objects"
DELAY_NS, TICK_NS = 35_000_000, 10_000_000
FOV_RAD = 1.15


def check_defaults(perception):
    """fusion_replay uses the defaults of the header. Stop if the robot's YAML has other values."""
    header = (Path(perception) / "include/dynamuhsim_perception/sensor_fusion.hpp").read_text()
    params = yaml.safe_load((Path(perception) / "config/dynamic_perception.yaml").read_text())["sensor_fusion_node"]["ros__parameters"]
    wrong = []
    for key, value in params["fusion"].items():
        found = re.search(rf"\b{key}\{{([^}}]+)\}}", header)
        default = None if not found else {"true": True, "false": False}.get(found[1]) if found[1] in ("true", "false") else float(found[1])
        if default is None or default != value:
            wrong.append(key)
    if (params["reorder_delay_s"], params["camera_horizontal_fov_rad"], params["publish_tentative"]) != (.035, FOV_RAD, False):
        wrong.append("reorder_delay_s, camera_horizontal_fov_rad hoặc publish_tentative")
    if wrong:
        raise ValueError(f"dynamic_perception.yaml khác giá trị mà fusion_replay dùng: {', '.join(wrong)}")


def ns_of(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def queue(arrivals):
    """arrivals: (receive ns, stamp ns, item) in receive order. Yields (emit ns, item) like flush_queue()."""
    waiting, k = [], 0
    now = arrivals[0][0] if arrivals else 0
    tick = now + TICK_NS
    while k < len(arrivals) or waiting:
        if k < len(arrivals) and arrivals[k][0] <= tick:
            now = arrivals[k][0]
            waiting.append(arrivals[k])
            k += 1
        else:
            now, tick = tick, tick + TICK_NS
        waiting.sort(key=lambda row: row[1])
        done = 0
        for received, _, item in waiting:
            if now - received < DELAY_NS and len(waiting) - done < 4:
                break
            yield now, item
            done += 1
        del waiting[:done]


class Disturbance:
    """Extra position noise and lost sensor messages. One seed gives the same draws at every level."""

    def __init__(self, noise_m, loss, seed, run):
        self.noise, self.loss = noise_m, loss
        self.rng = np.random.default_rng([seed, zlib.crc32(run.encode())])

    def __call__(self, points):
        """None when the message is lost, else the disturbed points. Always draws, so levels stay comparable."""
        lost, offset = self.rng.random() < self.loss, self.rng.normal(0, 1, (len(points), 2))
        return None if lost else np.asarray(points, float).reshape(-1, 2) + self.noise * offset


def camera_fov(tf, frame, stamp):
    try:
        t = tf.lookup_transform("odom", frame, Time(nanoseconds=stamp)).transform
    except TransformException:
        return "0 0 0 0"
    x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
    yaw = math.atan2(2 * (y * z - x * w), 2 * (x * z + y * w))  # optical Z axis
    return f"1 {t.translation.x!r} {t.translation.y!r} {yaw!r}"


def numbers(values):
    return " ".join(repr(float(v)) for v in values)


def refuse(program, sensors, transforms, disturb):
    """sensors: (receive ns, topic, message). Returns [(publish ns, FusedObjectArray)]."""
    from dynamuhsim_perception_msgs.msg import FusedObject, FusedObjectArray

    tf = Buffer(cache_time=Duration(seconds=600))
    for static, row in transforms:
        (tf.set_transform_static if static else tf.set_transform)(row, "bag")
    arrivals = []
    for received, topic, msg in sensors:
        points = ([(o.position.x, o.position.y) for o in msg.objects] if topic == LIDAR
                  else [(d.position_odom.x, d.position_odom.y) for d in msg.detections])
        moved = disturb(points)
        if moved is not None:
            arrivals.append((received, ns_of(msg.header.stamp), (topic, msg, moved)))
    order, lines = list(queue(arrivals)), []
    for _, (topic, msg, moved) in order:
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if topic == LIDAR:
            lines.append(f"L {stamp * 1e-9!r} {len(msg.objects)}")
            lines += [f"{o.id} {o.tracking_state} {o.motion_state} "
                      + numbers([*p, o.velocity.x, o.velocity.y, o.radius, o.confidence, *o.covariance])
                      + f" {o.age} {o.hits} {o.missed}" for o, p in zip(msg.objects, moved)]
        else:
            lines.append(f"C {stamp * 1e-9!r} {camera_fov(tf, msg.camera_frame_id, stamp)} {FOV_RAD} {len(msg.detections)}")
            lines += [f"{d.class_id} {d.class_name.replace(' ', '_') or '-'} "
                      + numbers([d.confidence, *p, d.depth_m]) + f" {d.valid_depth_samples} {int(d.has_odom_pose)}"
                      for d, p in zip(msg.detections, moved)]
    text = subprocess.run([str(program)], input="\n".join(lines), capture_output=True, text=True, check=True).stdout.splitlines()
    out, at = [], 0
    for published, (_, msg, _) in order:
        rows = [row.split() for row in text[at + 1:at + 1 + int(text[at])]]
        at += 1 + len(rows)
        result = FusedObjectArray(header=msg.header)
        result.header.frame_id = "odom"
        now = ns_of(msg.header.stamp) * 1e-9
        for row in rows:
            if row[2] == "0":  # tentative
                continue
            value = list(map(float, row))
            o = FusedObject(id=int(row[0]), class_id=int(row[1]), class_name="person" if row[1] == "1" else "unknown",
                            tracking_state=int(row[2]), motion_state=int(row[3]), source_mask=int(row[4]), radius=value[9],
                            confidence=value[10], semantic_confidence=value[11], covariance=value[12:28])
            o.position.x, o.position.y, o.velocity.x, o.velocity.y = value[5:9]
            ages = []
            for has, seconds, stamp in ((row[28], value[29], o.last_lidar_stamp), (row[30], value[31], o.last_camera_stamp)):
                if has == "1":
                    whole = math.floor(seconds)
                    stamp.sec, stamp.nanosec = divmod(whole * 10**9 + round((seconds - whole) * 1e9), 10**9)
                ages.append(max(0.0, now - seconds) if has == "1" else -1.0)
            o.lidar_age_s, o.camera_age_s = ages
            result.objects.append(o)
        out.append((published, result))
    return out
