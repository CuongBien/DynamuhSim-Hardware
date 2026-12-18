"""Xóa các điểm RGB-D thuộc về người đã được track khỏi /camera/obstacles_cloud cấp cho LOCAL costmap.

Node mới (không có trong AI4Robotics), cùng lý do với human_scan_filter: VoxelLayer của local costmap đánh dấu chân
người (z 0.028-0.32 m) còn SocialPredictionCritic/WindingCritic lại xử lý người đó lần nữa -> tính hai lần -> robot
dễ khựng trong hành lang. Mỗi track là một cột đứng bán kính `radius` (bỏ qua z).

collision_monitor và global costmap PHẢI dùng cloud THÔ (không qua node này).
Vào: cloud (PointCloud2, thường /camera/obstacles_cloud), tracks. Ra: cloud_out (/camera/obstacles_cloud_static).
"""

from __future__ import annotations

import numpy as np
import rclpy
from dynamuhsim_perception_msgs.msg import HumanTrackArray
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from .geom import quat_to_matrix
from .ros_utils import stamp_to_sec, tf_to_tq


def mask_points_near_columns(points_xyz: np.ndarray, translation, quaternion, centers_xy: np.ndarray,
                             radius: float) -> np.ndarray:
    """True cho điểm (frame cloud) nằm trong cột đứng bán kính radius quanh một tâm (frame track).

    (translation, quaternion) là TF frame cloud -> frame track (odom). Thuần numpy để unit test.
    """
    pts = np.asarray(points_xyz, dtype=float).reshape(-1, 3)
    cen = np.asarray(centers_xy, dtype=float).reshape(-1, 2)
    if len(pts) == 0 or len(cen) == 0:
        return np.zeros(len(pts), dtype=bool)
    R = quat_to_matrix(*quaternion)
    xy = (pts @ R.T + np.asarray(translation, dtype=float))[:, :2]
    d2 = ((xy[:, None, :] - cen[None, :, :]) ** 2).sum(-1)
    return (d2 < radius * radius).any(axis=1)


class HumanCloudFilter(Node):
    def __init__(self):
        super().__init__("human_cloud_filter")
        self.radius = float(self.declare_parameter("radius", 0.35).value)
        self.max_age = float(self.declare_parameter("max_track_age", 0.3).value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tracks = None
        # rgbd_obstacle_cloud_node phát RELIABLE KeepLast(5); local costmap nhận được cả reliable lẫn best effort.
        qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(PointCloud2, "cloud_out", qos)
        self.create_subscription(HumanTrackArray, "tracks", self._on_tracks, 10)
        self.create_subscription(PointCloud2, "cloud", self._on_cloud, qos)

    def _on_tracks(self, msg):
        self.tracks = msg

    def _on_cloud(self, msg: PointCloud2):
        tr = self.tracks
        if (tr is None or not tr.tracks or msg.width * msg.height == 0
                or abs(stamp_to_sec(msg.header.stamp) - stamp_to_sec(tr.header.stamp)) > self.max_age):
            self.pub.publish(msg)
            return
        try:
            tf = self.tf_buffer.lookup_transform(tr.header.frame_id, msg.header.frame_id, Time())
        except TransformException as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            self.pub.publish(msg)
            return
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=False)
        centers = np.array([[k.position.x, k.position.y] for k in tr.tracks])
        t, q = tf_to_tq(tf)
        hit = mask_points_near_columns(pts, t, q, centers, self.radius)
        if not hit.any():
            self.pub.publish(msg)
            return
        keep = pts[~hit].astype(np.float32)
        out = point_cloud2.create_cloud_xyz32(msg.header, keep.tolist())
        self.pub.publish(out)


def main():
    rclpy.init()
    node = HumanCloudFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
