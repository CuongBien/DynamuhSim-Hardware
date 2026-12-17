#!/usr/bin/env python3
"""ROS 2 Command Multiplexer routing Website, Teleop, and Nav2 into /cmd_vel_mux."""

import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from dynamuhsim_control.command_mux import CommandMultiplexer


class CommandMuxNode(Node):
    def __init__(self):
        super().__init__("command_multiplexer")
        self.declare_parameter("website_topic", "/cmd_vel_web")
        self.declare_parameter("teleop_topic", "/cmd_vel")
        self.declare_parameter("teleop_alt_topic", "/cmd_vel_teleop")
        self.declare_parameter("nav_topic", "/cmd_vel_smoothed")
        self.declare_parameter("accept_manual_topics", True)
        self.declare_parameter("out_topic", "/cmd_vel_mux")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("web_timeout_s", 0.35)
        self.declare_parameter("teleop_timeout_s", 0.45)
        self.declare_parameter("nav_timeout_s", 0.50)
        self.declare_parameter("release_hold_s", 0.25)

        out_topic = str(self.get_parameter("out_topic").value)
        if out_topic == "/dynamuhsim/cmd_vel":
            raise ValueError("CommandMultiplexer must feed CommandOwner, never motors directly")

        self.mux = CommandMultiplexer(
            web_timeout_s=float(self.get_parameter("web_timeout_s").value),
            teleop_timeout_s=float(self.get_parameter("teleop_timeout_s").value),
            nav_timeout_s=float(self.get_parameter("nav_timeout_s").value),
            release_hold_s=float(self.get_parameter("release_hold_s").value),
        )
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/command_mux/diagnostics", 5)
        self.last_source = None
        self.last_diag_at = 0.0

        topics = (
            (str(self.get_parameter("website_topic").value), "website"),
            (str(self.get_parameter("teleop_topic").value), "teleop"),
            (str(self.get_parameter("teleop_alt_topic").value), "teleop"),
            (str(self.get_parameter("nav_topic").value), "nav2"),
        )
        accept_manual_topics = self.get_parameter("accept_manual_topics").value
        for topic, source in topics:
            # BEST_EFFORT subscription receives from both RELIABLE and BEST_EFFORT publishers.
            if source == "nav2" or accept_manual_topics:
                self.create_subscription(Twist, topic, lambda m, s=source: self._on_cmd(s, m), qos)

        rate = max(5.0, float(self.get_parameter("rate_hz").value))
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f"Command multiplexer ready -> {out_topic}")

    def _on_cmd(self, source, msg):
        unsupported = msg.linear.z != 0.0 or msg.angular.x != 0.0 or msg.angular.y != 0.0
        self.mux.submit(source, (msg.linear.x, msg.linear.y, msg.angular.z), unsupported)
        self._publish(emit_idle=False)

    def _tick(self):
        self._publish(emit_idle=True)

    def _publish(self, emit_idle):
        source, vel = self.mux.output()
        changed = source != self.last_source
        if source != "idle" or changed or emit_idle:
            out = Twist()
            out.linear.x, out.linear.y, out.angular.z = vel
            self.pub.publish(out)
        self.last_source = source

        now = time.monotonic()
        if changed or now - self.last_diag_at >= 0.5:
            self.last_diag_at = now
            diag = DiagnosticArray()
            diag.header.stamp = self.get_clock().now().to_msg()
            diag.status = [
                DiagnosticStatus(
                    name="command_multiplexer",
                    hardware_id="dynamuhsim_base",
                    level=DiagnosticStatus.OK,
                    message=source,
                    values=[
                        KeyValue(key="active_source", value=source),
                        KeyValue(key="vx", value=f"{vel[0]:.3f}"),
                        KeyValue(key="vy", value=f"{vel[1]:.3f}"),
                        KeyValue(key="wz", value=f"{vel[2]:.3f}"),
                    ],
                )
            ]
            self.diag_pub.publish(diag)


def main():
    rclpy.init()
    node = CommandMuxNode()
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
