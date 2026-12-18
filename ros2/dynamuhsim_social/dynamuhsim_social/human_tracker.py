"""Bám vết người trong frame odom (camera + LiDAR), phát track đã xác nhận ở nhịp cố định.

Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/human_tracker.py.
Thay đổi: đầu vào camera là detection của E09.3 (dynamuhsim_perception_msgs/HumanDetectionArray, YOLO26n
TensorRT) qua e09_input.detections_to_arrays (lọc + bù tâm thân), không còn keypoint (Hướng C).

Vào: detections (E09 HumanDetectionArray, remap từ /perception/human_detections), scan hoặc leg_tracks.
Ra: tracks (HumanTrackArray), track_markers (MarkerArray).
Tùy chọn log_csv: ghi track + pose robot mỗi nhịp phát -> dữ liệu tự thu, tự gán nhãn
(dùng cho scripts/eval_tracks.py và scripts/nav_metrics.py).
"""

from __future__ import annotations

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from dynamuhsim_perception_msgs.msg import HumanDetectionArray, HumanTrack, HumanTrackArray
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .e09_input import E09InputParams, detections_to_arrays
from .geom import cluster_scan, scan_to_points, transform_points, yaw_from_quat
from .ros_utils import CsvLogger, sec_to_stamp, stamp_to_sec, tf_to_tq
from .tracking import Tracker, TrackerParams


class HumanTrackerNode(Node):
    def __init__(self):
        super().__init__("human_tracker")
        p = self.declare_parameter
        self.frame = p("target_frame", "odom").value
        self.base = p("base_frame", "base_link").value
        rate = float(p("publish_rate", 10.0).value)
        self.use_lidar = bool(p("use_lidar", True).value)
        # clusters: tâm cụm scan thô (geom.cluster_scan) như trước. leg_tracks: dùng đầu ra của leg_pose_tracker
        # (cặp chân đã ghép + hướng thân, Gao et al.) -> tâm người chính xác hơn, bỏ được tường/đồ vật, có yaw.
        self.lidar_input = str(p("lidar_input", "clusters").value)
        self.yaw_max_age = float(p("yaw_max_age", 0.3).value)
        self.yaw_gate = float(p("yaw_gate", 0.5).value)
        self.lidar_max_range = float(p("lidar_max_range", 6.0).value)
        self.cluster_gap = float(p("lidar_cluster_gap", 0.15).value)
        self.cluster_max_w = float(p("lidar_max_cluster_width", 0.8).value)
        tp = TrackerParams()
        for name in vars(tp):
            setattr(tp, name, type(getattr(tp, name))(p(name, getattr(tp, name)).value))
        self.tracker = Tracker(tp)
        self.log = CsvLogger(p("log_csv", "").value,
                             ["t", "id", "x", "y", "vx", "vy", "source", "time_since_camera", "yaw", "kp"])
        # Hướng C: chỉ phát / ghi keypoint còn "tươi" (đo trong vòng kp_max_age giây).
        self.kp_max_age = float(p("kp_max_age", 0.3).value)
        ep = E09InputParams()
        for name in vars(ep):
            setattr(ep, name, type(getattr(ep, name))(p(name, getattr(ep, name)).value))
        self.e09 = ep

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(HumanTrackArray, "tracks", 10)
        self.viz = self.create_publisher(MarkerArray, "track_markers", 10)
        # E09.3 phát RELIABLE KeepLast; nhận reliable để khớp QoS như rgbd_obstacle_cloud_node (README E09 2.3).
        det_qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(HumanDetectionArray, "detections", self._on_det, det_qos)
        if self.use_lidar and self.lidar_input == "leg_tracks":
            self.create_subscription(HumanTrackArray, "leg_tracks", self._on_leg_tracks, 10)
        elif self.use_lidar:
            self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self._publish)
        self.t_latest = None

    def _camera_origin(self, msg: HumanDetectionArray):
        """Vị trí camera (x, y) trong odom tại stamp ảnh; None nếu chưa tra được TF (bỏ bù tâm thân)."""
        if not msg.camera_frame_id or self.e09.torso_offset == 0.0:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, msg.camera_frame_id, Time.from_msg(msg.header.stamp),
                                                 timeout=Duration(seconds=0.02))
        except TransformException:
            return None
        (x, y, _), _ = tf_to_tq(tf)
        return (x, y)

    def _on_det(self, msg: HumanDetectionArray):
        if msg.header.frame_id != self.frame:
            self.get_logger().warning(f"detections ở frame {msg.header.frame_id}, cần {self.frame}",
                                      throttle_duration_sec=5.0)
            return
        t = stamp_to_sec(msg.header.stamp)
        pos, ranges, confs = detections_to_arrays(msg.detections, self.e09, self._camera_origin(msg))
        self.tracker.update_camera(t, pos, ranges, confs, None)
        self.t_latest = max(t, self.t_latest or t)

    def _on_scan(self, msg: LaserScan):
        pts, _ = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                                min(msg.range_max, self.lidar_max_range))
        cents = cluster_scan(pts, gap=self.cluster_gap, max_width=self.cluster_max_w)
        if not len(cents):
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, msg.header.frame_id,
                                                 Time.from_msg(msg.header.stamp),
                                                 timeout=Duration(seconds=0.03))
        except TransformException:
            return
        tr, q = tf_to_tq(tf)
        cw = transform_points(np.c_[cents, np.zeros(len(cents))], tr, q)[:, :2]
        t = stamp_to_sec(msg.header.stamp)
        self.tracker.update_lidar(t, cw)
        self.t_latest = max(t, self.t_latest or t)

    def _on_leg_tracks(self, msg: HumanTrackArray):
        if msg.header.frame_id != self.frame:
            self.get_logger().warning(f"leg_tracks ở frame {msg.header.frame_id}, cần {self.frame}",
                                      throttle_duration_sec=5.0)
            return
        t = stamp_to_sec(msg.header.stamp)
        if not msg.tracks:
            self.tracker.update_lidar(t, np.zeros((0, 2)))
            return
        pos = np.array([[k.position.x, k.position.y] for k in msg.tracks])
        self.tracker.update_lidar(t, pos)
        yk = [i for i, k in enumerate(msg.tracks) if k.has_yaw]
        if yk:
            self.tracker.update_orientation(t, pos[yk], [msg.tracks[i].yaw for i in yk],
                                            [msg.tracks[i].yaw_rate for i in yk],
                                            [msg.tracks[i].yaw_std for i in yk], gate=self.yaw_gate)
        self.t_latest = max(t, self.t_latest or t)

    def _publish(self):
        if self.t_latest is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        # Dự đoán về thời điểm hiện tại (không lưu vào trạng thái), tối đa 0.2 s về phía trước.
        t = min(now, self.t_latest + 0.2) if now > 0 else self.t_latest
        out = HumanTrackArray()
        out.header.frame_id = self.frame
        out.header.stamp = sec_to_stamp(t)
        markers = MarkerArray()
        dm = Marker()
        dm.action = Marker.DELETEALL
        markers.markers.append(dm)
        for tr in self.tracker.confirmed():
            x = self.tracker.predicted_state(tr, t)
            ht = HumanTrack(id=int(tr.id), position=Point(x=float(x[0]), y=float(x[1]), z=0.0),
                            velocity=Vector3(x=float(x[2]), y=float(x[3]), z=0.0),
                            confidence=float(tr.conf), source=int(tr.source),
                            time_since_camera=float(t - tr.last_camera))
            yaw_txt = ""
            if tr.yaw_t >= 0 and t - tr.yaw_t <= self.yaw_max_age:
                ht.has_yaw = True
                ht.yaw = float(tr.yaw + tr.yaw_rate * (t - tr.yaw_t))
                ht.yaw_rate, ht.yaw_std = float(tr.yaw_rate), float(tr.yaw_std)
                yaw_txt = f"{ht.yaw:.4f}"
            kp_txt = ""
            if tr.keypoints is not None and tr.keypoints_t == tr.last_camera and \
                    t - tr.keypoints_t <= self.kp_max_age:
                ht.keypoints = [float(v) for v in tr.keypoints.reshape(-1)]
                # Ghi kèm thời điểm đo để st_prepare_robot.py dựng lại keypoint đúng lúc.
                kp_txt = f"{tr.keypoints_t:.4f} " + " ".join(f"{v:.3f}" for v in tr.keypoints.reshape(-1))
            out.tracks.append(ht)
            self.log.row(f"{t:.4f}", tr.id, f"{x[0]:.4f}", f"{x[1]:.4f}", f"{x[2]:.4f}",
                         f"{x[3]:.4f}", tr.source, f"{t - tr.last_camera:.3f}", yaw_txt, kp_txt)
            m = Marker()
            m.header = out.header
            m.ns, m.id, m.type = "tracks", int(tr.id), Marker.CYLINDER
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x[0]), float(x[1]), 0.85
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = 0.4, 0.4, 1.7
            m.color.r, m.color.g, m.color.b, m.color.a = (0.2, 0.6, 1.0, 0.6) if tr.source == 0 \
                else (1.0, 0.6, 0.1, 0.6)
            markers.markers.append(m)
            txt = Marker()
            txt.header = out.header
            txt.ns, txt.id, txt.type = "track_ids", int(tr.id), Marker.TEXT_VIEW_FACING
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = float(x[0]), float(x[1]), 1.9
            txt.scale.z = 0.25
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = str(tr.id)
            markers.markers.append(txt)
        # Pose robot vào cùng CSV (id = 0) để tính chỉ số điều hướng offline.
        if self.log.f is not None:
            try:
                tf = self.tf_buffer.lookup_transform(self.frame, self.base, Time())
                (rx, ry, _), q = tf_to_tq(tf)
                self.log.row(f"{t:.4f}", 0, f"{rx:.4f}", f"{ry:.4f}", "", "", "robot", "",
                             f"{yaw_from_quat(*q):.4f}", "")
            except TransformException:
                pass
        self.pub.publish(out)
        self.viz.publish(markers)

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = HumanTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
