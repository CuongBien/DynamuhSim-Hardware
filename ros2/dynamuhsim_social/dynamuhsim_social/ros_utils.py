# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/ros_utils.py
"""Tiện ích ROS dùng chung giữa các node."""

from __future__ import annotations

import csv
import os

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point
from rclpy.time import Time
from visualization_msgs.msg import Marker


def stamp_to_sec(stamp: TimeMsg) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(t: float) -> TimeMsg:
    return Time(nanoseconds=int(round(t * 1e9))).to_msg()


def tf_to_tq(tf):
    tr, q = tf.transform.translation, tf.transform.rotation
    return (tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w)


def line_marker(ns: str, mid: int, frame: str, stamp, xs, ys, z: float, rgba, width: float = 0.05):
    m = Marker()
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.ns = ns
    m.id = mid
    m.type = Marker.LINE_STRIP
    m.action = Marker.ADD
    m.scale.x = width
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    m.pose.orientation.w = 1.0
    m.lifetime.nanosec = 400_000_000
    for x, y in zip(xs, ys):
        m.points.append(Point(x=float(x), y=float(y), z=z))
    return m


def circle_marker(ns, mid, frame, stamp, cx, cy, r, z, rgba, width=0.02, n=24):
    ang = np.linspace(0, 2 * np.pi, n + 1)
    return line_marker(ns, mid, frame, stamp, cx + r * np.cos(ang), cy + r * np.sin(ang), z, rgba, width)


def delete_all(frame: str) -> Marker:
    m = Marker()
    m.header.frame_id = frame
    m.action = Marker.DELETEALL
    return m


class CsvLogger:
    """Ghi CSV đơn giản; path rỗng = tắt. Thư mục được tạo tự động."""

    def __init__(self, path: str, header):
        self.f = None
        if path:
            path = os.path.abspath(os.path.expanduser(path))
            os.makedirs(os.path.dirname(path), exist_ok=True)
            self.f = open(path, "w", newline="")
            self.w = csv.writer(self.f)
            self.w.writerow(header)

    def row(self, *values):
        if self.f:
            self.w.writerow(values)

    def flush(self):
        if self.f:
            self.f.flush()

    def close(self):
        if self.f:
            self.f.close()
            self.f = None
