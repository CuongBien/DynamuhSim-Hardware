#!/usr/bin/env python3
"""Mecanum forward-kinematics wheel odometry from /dynamuhsim/joint_states."""

import math
import yaml

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

JOINT_ORDER = (
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
)


class MecanumOdomNode(Node):
    """Integrate 4-wheel Mecanum joint velocities into /wheel/odom."""

    def __init__(self) -> None:
        super().__init__("mecanum_odom_node")
        self.declare_parameter("dimensions_file", "")
        self.declare_parameter("wheel_radius", 0.031)
        self.declare_parameter("half_length", 0.055)
        self.declare_parameter("half_width", 0.090)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("publish_tf", False)
        self.declare_parameter("joint_states_topic", "/dynamuhsim/joint_states")
        self.declare_parameter("odom_topic", "/wheel/odom")

        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.half_length = float(self.get_parameter("half_length").value)
        self.half_width = float(self.get_parameter("half_width").value)
        dims_path = str(self.get_parameter("dimensions_file").value).strip()
        if dims_path:
            with open(dims_path, "r", encoding="utf-8") as handle:
                dims = yaml.safe_load(handle) or {}
            wheels = dims.get("wheels", {})
            self.wheel_radius = float(wheels.get("radius", self.wheel_radius))
            self.half_length = float(wheels.get("half_length", self.half_length))
            self.half_width = float(wheels.get("half_width", self.half_width))

        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_stamp_ns: int | None = None

        self.odom_pub = self.create_publisher(Odometry, str(self.get_parameter("odom_topic").value), 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(
            JointState, str(self.get_parameter("joint_states_topic").value), self._on_joint_states, qos
        )
        self.get_logger().info(
            f"Mecanum odom ready (r={self.wheel_radius:.4f}, L={self.half_length:.4f}, "
            f"W={self.half_width:.4f}, publish_tf={self.publish_tf})"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        if len(msg.name) < 4 or len(msg.velocity) < 4:
            return
        vel_by_name = dict(zip(msg.name, msg.velocity))
        try:
            w_fl, w_fr, w_rl, w_rr = (float(vel_by_name[name]) for name in JOINT_ORDER)
        except KeyError:
            return
        if not all(math.isfinite(v) for v in (w_fl, w_fr, w_rl, w_rr)):
            return

        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg.header.stamp.sec < 0 or stamp_ns <= 0:
            stamp_ns = self.get_clock().now().nanoseconds

        if self.last_stamp_ns is None:
            self.last_stamp_ns = stamp_ns
            return
        dt = (stamp_ns - self.last_stamp_ns) * 1e-9
        self.last_stamp_ns = stamp_ns
        if dt <= 0.0 or dt > 1.0:
            return

        r = self.wheel_radius
        lx_ly = self.half_length + self.half_width
        if r <= 0.0 or lx_ly <= 0.0:
            return

        vx = 0.25 * r * (w_fl + w_fr + w_rl + w_rr)
        vy = 0.25 * r * (-w_fl + w_fr + w_rl - w_rr)
        wz = (0.25 * r / lx_ly) * (-w_fl + w_fr - w_rl + w_rr)

        mid_yaw = self.yaw + 0.5 * wz * dt
        cos_y = math.cos(mid_yaw)
        sin_y = math.sin(mid_yaw)
        self.x += (vx * cos_y - vy * sin_y) * dt
        self.y += (vx * sin_y + vy * cos_y) * dt
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))

        qz = math.sin(0.5 * self.yaw)
        qw = math.cos(0.5 * self.yaw)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp if msg.header.stamp.sec > 0 else self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.05

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.02
        odom.twist.covariance[35] = 0.03
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header = odom.header
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)


def main() -> None:
    rclpy.init()
    node = MecanumOdomNode()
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
