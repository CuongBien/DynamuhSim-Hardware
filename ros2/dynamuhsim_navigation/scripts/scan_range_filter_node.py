#!/usr/bin/env python3
"""Independent LiDAR range filter node: /scan -> /scan_slam without modifying /scan."""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from dynamuhsim_control.offline_slam_utils import filter_laser_scan_ranges


class ScanRangeFilterNode(Node):
    """Filter LaserScan beams beyond [min_range_m, max_range_m] for SLAM Toolbox."""

    def __init__(self) -> None:
        super().__init__("scan_range_filter_node")
        self.declare_parameter("in_topic", "/scan")
        self.declare_parameter("out_topic", "/scan_slam")
        self.declare_parameter("min_range_m", 0.12)
        self.declare_parameter("max_range_m", 8.0)
        self.declare_parameter("use_nan", True)

        in_topic = str(self.get_parameter("in_topic").value)
        out_topic = str(self.get_parameter("out_topic").value)
        self._min_range_m = float(self.get_parameter("min_range_m").value)
        self._max_range_m = float(self.get_parameter("max_range_m").value)
        self._replace_with = "nan" if bool(self.get_parameter("use_nan").value) else "inf"

        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self._pub = self.create_publisher(LaserScan, out_topic, pub_qos)
        self._sub = self.create_subscription(LaserScan, in_topic, self._on_scan, sub_qos)

        self._msg_count = 0
        self._total_kept = 0
        self._total_rejected = 0
        self.get_logger().info(
            f"Scan range filter ready: {in_topic} -> {out_topic}, "
            f"range=[{self._min_range_m:.2f}, {self._max_range_m:.2f}]m, "
            f"replace_with={self._replace_with}"
        )

    def _on_scan(self, msg: LaserScan) -> None:
        filtered, kept, rejected = filter_laser_scan_ranges(
            msg.ranges,
            sensor_range_min=msg.range_min,
            sensor_range_max=msg.range_max,
            filter_min_m=self._min_range_m,
            filter_max_m=self._max_range_m,
            replace_with=self._replace_with,
        )
        self._msg_count += 1
        self._total_kept += kept
        self._total_rejected += rejected

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = filtered
        out.intensities = list(msg.intensities) if msg.intensities else []
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = ScanRangeFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
