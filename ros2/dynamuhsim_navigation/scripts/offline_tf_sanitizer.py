#!/usr/bin/env python3
"""Sanitize replayed /bag/tf messages by stripping map->odom (and optionally odom->base)."""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from dynamuhsim_control.offline_slam_utils import filter_tf_transforms


class OfflineTfSanitizerNode(Node):
    """Republish ``/bag/tf`` onto ``/tf`` while removing stale localization/odom edges."""

    def __init__(self) -> None:
        super().__init__("offline_tf_sanitizer")
        self.declare_parameter("in_topic", "/bag/tf")
        self.declare_parameter("out_topic", "/tf")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("strip_map_odom", True)
        self.declare_parameter("strip_odom_base", False)

        in_topic = str(self.get_parameter("in_topic").value)
        out_topic = str(self.get_parameter("out_topic").value)
        map_frame = str(self.get_parameter("map_frame").value)
        odom_frame = str(self.get_parameter("odom_frame").value)
        base_frame = str(self.get_parameter("base_frame").value)
        strip_map_odom = bool(self.get_parameter("strip_map_odom").value)
        strip_odom_base = bool(self.get_parameter("strip_odom_base").value)

        self._strip_pairs = []
        if strip_map_odom:
            self._strip_pairs.append((map_frame, odom_frame))
        if strip_odom_base:
            self._strip_pairs.append((odom_frame, base_frame))

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
        )
        self._pub = self.create_publisher(TFMessage, out_topic, qos)
        self._sub = self.create_subscription(TFMessage, in_topic, self._on_tf, qos)

        self._kept_count = 0
        self._dropped_count = 0
        self.get_logger().info(
            f"Offline TF sanitizer ready: {in_topic} -> {out_topic}, stripping={self._strip_pairs}"
        )

    def _on_tf(self, msg: TFMessage) -> None:
        kept = filter_tf_transforms(msg.transforms, self._strip_pairs)
        self._kept_count += len(kept)
        self._dropped_count += len(msg.transforms) - len(kept)
        if not kept:
            return
        out = TFMessage()
        out.transforms = kept
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = OfflineTfSanitizerNode()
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
