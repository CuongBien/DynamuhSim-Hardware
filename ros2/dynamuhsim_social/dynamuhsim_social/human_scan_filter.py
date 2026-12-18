# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/human_scan_filter.py
"""Xóa các điểm LiDAR thuộc về người đã được track khỏi scan cấp cho costmap.

Lý do: nếu không xóa, người vừa là vật cản tĩnh (có inflation) trong costmap vừa là đối tượng
được dự báo trong critic -> tính hai lần -> robot dễ "đóng băng".
collision_monitor PHẢI dùng /scan THÔ (không qua node này).
Vào: scan, tracks. Ra: scan_out (thường remap thành /scan_static).
"""

from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from dynamuhsim_perception_msgs.msg import HumanTrackArray
from tf2_ros import Buffer, TransformException, TransformListener

from .geom import invert, mask_scan_near, scan_to_points
from .ros_utils import stamp_to_sec, tf_to_tq


class HumanScanFilter(Node):
    def __init__(self):
        super().__init__("human_scan_filter")
        self.radius = float(self.declare_parameter("radius", 0.35).value)
        self.max_age = float(self.declare_parameter("max_track_age", 0.3).value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tracks = None
        self.pub = self.create_publisher(LaserScan, "scan_out", qos_profile_sensor_data)
        self.create_subscription(HumanTrackArray, "tracks", self._on_tracks, 10)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)

    def _on_tracks(self, msg):
        self.tracks = msg

    def _on_scan(self, msg: LaserScan):
        out = msg
        tr = self.tracks
        if tr is not None and tr.tracks and abs(stamp_to_sec(msg.header.stamp)
                                                 - stamp_to_sec(tr.header.stamp)) <= self.max_age:
            try:
                tf = self.tf_buffer.lookup_transform(tr.header.frame_id, msg.header.frame_id, Time())
                t, q = tf_to_tq(tf)
                R, b = invert(t, q)  # frame track -> frame scan
                centers = np.array([[k.position.x, k.position.y, 0.0] for k in tr.tracks]) @ R.T + b
                pts, idx = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                          msg.range_min, msg.range_max)
                hit = mask_scan_near(pts, centers[:, :2], self.radius)
                if hit.any():
                    ranges = np.asarray(msg.ranges, dtype=np.float32).copy()
                    ranges[idx[hit]] = np.inf  # inf: costmap vẫn raytrace để xóa vết cũ
                    out = LaserScan()
                    out.header, out.angle_min, out.angle_max = msg.header, msg.angle_min, msg.angle_max
                    out.angle_increment, out.time_increment = msg.angle_increment, msg.time_increment
                    out.scan_time, out.range_min, out.range_max = msg.scan_time, msg.range_min, msg.range_max
                    out.ranges = ranges.tolist()
                    out.intensities = msg.intensities
            except TransformException as exc:
                self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = HumanScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
