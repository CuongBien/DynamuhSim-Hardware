# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/leg_pose_tracker.py
"""Node ROS 2: vị trí + hướng thân người từ LiDAR 2D (Gao et al., JIRS 2025), chạy CPU.

Vào:  scan (sensor_msgs/LaserScan), TF scan -> target_frame (odom) và scan -> base_frame (base_link).
Ra:   leg_tracks (HumanTrackArray, frame odom, có has_yaw/yaw/yaw_rate/yaw_std, source = LIDAR)
      leg_markers (MarkerArray: chân, mũi tên hướng, nhãn vùng ý định).
Tùy chọn log_csv: t, id, x, y, vx, vy, yaw, yaw_rate, yaw_std, n_legs, zone, moved.

Tham số phần cứng (xem docs/HUONG_FRONTAL_LIDAR.md):
  lidar_profile: rplidar_c1 | ydlidar_x3   -> ngưỡng mặc định suy từ bước góc, tần số, nhiễu tầm
  lidar_height: độ cao mặt quét (m)        -> bán kính chân, độ mở hai chân, tốc độ vung chân
  footprint_length/width, self_filter_margin: bỏ điểm rơi vào thân xe (trụ khung, dây, bánh).
Mọi trường của LegParams / PoseParams đều ghi đè được bằng tham số cùng tên.
"""

from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from dynamuhsim_perception_msgs.msg import HumanTrack, HumanTrackArray
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .geom import transform_points
from .leg_pose import ZONE_NAMES, LegParams, LegPoseTracker, PoseParams, dataclass_overrides, detect_legs
from .ros_utils import CsvLogger, stamp_to_sec, tf_to_tq


class LegPoseTrackerNode(Node):
    def __init__(self):
        super().__init__("leg_pose_tracker")
        p = self.declare_parameter
        self.frame = p("target_frame", "odom").value
        self.base = p("base_frame", "base_link").value
        profile = p("lidar_profile", "rplidar_c1").value
        height = float(p("lidar_height", 0.25).value)
        self.foot_l = float(p("footprint_length", 0.255).value)
        self.foot_w = float(p("footprint_width", 0.22).value)
        self.self_margin = float(p("self_filter_margin", 0.05).value)
        self.publish_unconfirmed = bool(p("publish_unconfirmed", False).value)
        self.tf_timeout = float(p("tf_timeout", 0.05).value)
        # Mặc định suy từ phần cứng, rồi cho ghi đè từng trường bằng tham số cùng tên.
        self.lp = dataclass_overrides(LegParams.for_hardware(profile, height),
                                      lambda n, d: p(n, d).value)
        pp = dataclass_overrides(PoseParams.for_hardware(profile, height),
                                 lambda n, d: p(n, d).value)
        self.tracker = LegPoseTracker(pp)
        self.get_logger().info(
            f"LiDAR {profile}, mặt quét {height:.2f} m: phát hiện chân {self.lp.range_min:.2f}-"
            f"{self.lp.range_max:.2f} m, r_chân {self.lp.leg_radius * 100:.1f} cm, "
            f"hai chân <= {pp.max_pair_sep:.2f} m, vung {pp.swing_speed:.1f} m/s")
        self.log = CsvLogger(p("log_csv", "").value,
                             ["t", "id", "x", "y", "vx", "vy", "yaw", "yaw_rate", "yaw_std", "n_legs", "zone",
                              "moved"])

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(HumanTrackArray, "leg_tracks", 10)
        self.viz = self.create_publisher(MarkerArray, "leg_markers", 10)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self._self_key = None
        self._self_range = None
        self._times = []
        self.create_timer(10.0, self._report)

    # ------------------------------------------------------------------ lọc thân xe
    def _self_filter(self, msg: LaserScan) -> bool:
        """Mỗi tia: khoảng cách mà điểm gần hơn thì nằm trong hộp thân xe + biên (trụ khung 3 tầng, dây, bánh).

        TF base <- laser là tĩnh nên chỉ tính lại khi cấu hình scan đổi.
        """
        n = len(msg.ranges)
        key = (msg.header.frame_id, n, msg.angle_min, msg.angle_increment)
        if self._self_key == key:
            return True
        try:
            tf = self.tf_buffer.lookup_transform(self.base, msg.header.frame_id, Time())
        except TransformException:
            return False
        t, q = tf_to_tq(tf)
        ang = msg.angle_min + msg.angle_increment * np.arange(n)
        hx, hy = self.foot_l / 2 + self.self_margin, self.foot_w / 2 + self.self_margin
        rmax = math.hypot(hx, hy) + math.hypot(t[0], t[1])
        self_range = np.zeros(n)
        for rr in np.linspace(0.0, rmax, 60)[1:]:
            pb = transform_points(np.stack([rr * np.cos(ang), rr * np.sin(ang), np.zeros(n)], -1), t, q)
            inside = (np.abs(pb[:, 0]) <= hx) & (np.abs(pb[:, 1]) <= hy)
            self_range = np.where(inside, rr, self_range)
        self._self_range = self_range
        self._self_key = key
        return True

    # ------------------------------------------------------------------ scan
    def _on_scan(self, msg: LaserScan):
        t0 = time.perf_counter()
        if not self._self_filter(msg):
            self.get_logger().warning(f"chưa có TF {self.base} <- {msg.header.frame_id}",
                                      throttle_duration_sec=5.0)
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, msg.header.frame_id,
                                                 Time.from_msg(msg.header.stamp),
                                                 timeout=Duration(seconds=self.tf_timeout))
        except TransformException as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            return
        ranges = np.asarray(msg.ranges, dtype=float)
        valid = ~(ranges <= self._self_range)
        legs = detect_legs(ranges, msg.angle_min, msg.angle_increment, self.lp, valid)
        tr, q = tf_to_tq(tf)
        sensor = transform_points(np.zeros((1, 3)), tr, q)[0, :2]
        if len(legs):
            xy = transform_points(np.c_[legs[:, :2], np.zeros(len(legs))], tr, q)[:, :2]
            legs = np.c_[xy, legs[:, 2:]]
        t = stamp_to_sec(msg.header.stamp)
        poses = self.tracker.step(t, legs, sensor)
        self._publish(msg.header.stamp, t, poses, legs)
        self._times.append(time.perf_counter() - t0)

    def _publish(self, stamp, t, poses, legs):
        out = HumanTrackArray()
        out.header.frame_id = self.frame
        out.header.stamp = stamp
        ma = MarkerArray()
        dm = Marker()
        dm.action = Marker.DELETEALL
        ma.markers.append(dm)
        for k in poses:
            if not (k.confirmed or self.publish_unconfirmed):
                continue
            conf = 0.9 if k.moved else 0.5      # chưa từng di chuyển có thể là chân bàn ghế
            out.tracks.append(HumanTrack(
                id=int(k.id), position=Point(x=k.x, y=k.y, z=0.0), velocity=Vector3(x=k.vx, y=k.vy, z=0.0),
                confidence=conf, source=HumanTrack.SOURCE_LIDAR, time_since_camera=float("inf"),
                has_yaw=True, yaw=k.yaw, yaw_rate=k.yaw_rate, yaw_std=k.yaw_std))
            self.log.row(f"{t:.4f}", k.id, f"{k.x:.4f}", f"{k.y:.4f}", f"{k.vx:.4f}", f"{k.vy:.4f}",
                         f"{k.yaw:.4f}", f"{k.yaw_rate:.4f}", f"{k.yaw_std:.4f}", k.n_legs, ZONE_NAMES[k.zone],
                         int(k.moved))
            ma.markers += self._markers(out.header, k)
        self.pub.publish(out)
        self.viz.publish(ma)

    @staticmethod
    def _markers(header, k):
        arrow = Marker()
        arrow.header = header
        arrow.ns, arrow.id, arrow.type = "yaw", int(k.id), Marker.ARROW
        arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = k.x, k.y, 0.2
        arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(k.yaw / 2), math.cos(k.yaw / 2)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.5, 0.06, 0.06
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (0.1, 0.9, 0.3, 0.9) if k.moved \
            else (0.7, 0.7, 0.7, 0.7)
        out = [arrow]
        for j, (leg, rgb) in enumerate(((k.left, (0.2, 0.4, 1.0)), (k.right, (1.0, 0.3, 0.2)))):
            m = Marker()
            m.header = header
            m.ns, m.id, m.type = "legs", int(k.id) * 2 + j, Marker.CYLINDER
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(leg[0]), float(leg[1]), 0.1
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.09
            m.scale.z = 0.2
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 0.8 if k.n_legs == 2 else 0.4
            out.append(m)
        txt = Marker()
        txt.header = header
        txt.ns, txt.id, txt.type = "zone", int(k.id), Marker.TEXT_VIEW_FACING
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = k.x, k.y, 0.55
        txt.scale.z = 0.12
        txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
        txt.text = f"{k.id} {ZONE_NAMES[k.zone]} {math.degrees(k.yaw):.0f}°±{math.degrees(k.yaw_std):.0f}"
        out.append(txt)
        return out

    def _report(self):
        if self._times:
            a = np.array(self._times) * 1e3
            self.get_logger().info(f"xử lý scan: trung bình {a.mean():.2f} ms, p95 {np.percentile(a, 95):.2f} ms, "
                                   f"{len(a) / 10.0:.1f} Hz, {len(self.tracker.tracks)} track")
            self._times = []
        self.log.flush()

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = LegPoseTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
