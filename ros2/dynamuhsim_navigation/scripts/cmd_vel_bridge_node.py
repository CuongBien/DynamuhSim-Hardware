#!/usr/bin/env python3
"""Bridge Nav2 /cmd_vel -> /dynamuhsim/cmd_vel (Best Effort) and auto-unlock WAITING_ZERO_CMD."""

import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class CmdVelBridge(Node):
    """Forward fresh Nav2 Twist commands to micro-ROS and send zero when ESP32 awaits unlock."""

    def __init__(self) -> None:
        super().__init__("cmd_vel_bridge")
        self.declare_parameter("in_topic", "/cmd_vel")
        self.declare_parameter("out_topic", "/dynamuhsim/cmd_vel")
        self.declare_parameter("diagnostics_topic", "/dynamuhsim/diagnostics")
        self.declare_parameter("allow_strafe", True)
        self.declare_parameter("max_vx", 0.30)
        self.declare_parameter("max_vy", 0.25)
        self.declare_parameter("max_wz", 1.00)
        self.declare_parameter("command_timeout_s", 0.25)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.allow_strafe = bool(self.get_parameter("allow_strafe").value)
        self.max_vx = float(self.get_parameter("max_vx").value)
        self.max_vy = float(self.get_parameter("max_vy").value)
        self.max_wz = float(self.get_parameter("max_wz").value)
        self.timeout_s = float(self.get_parameter("command_timeout_s").value)

        self._last_cmd = Twist()
        self._last_cmd_at = 0.0
        self._waiting_zero = False

        best_effort_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._pub = self.create_publisher(
            Twist, str(self.get_parameter("out_topic").value), best_effort_qos
        )
        self.create_subscription(
            Twist, str(self.get_parameter("in_topic").value), self._on_cmd_vel, 10
        )
        self.create_subscription(
            DiagnosticArray,
            str(self.get_parameter("diagnostics_topic").value),
            self._on_diagnostics,
            best_effort_qos,
        )
        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(
            f"cmd_vel_bridge ready ({self.get_parameter('in_topic').value} -> "
            f"{self.get_parameter('out_topic').value}, allow_strafe={self.allow_strafe})"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        clamped = Twist()
        clamped.linear.x = max(-self.max_vx, min(self.max_vx, float(msg.linear.x)))
        clamped.linear.y = (
            max(-self.max_vy, min(self.max_vy, float(msg.linear.y))) if self.allow_strafe else 0.0
        )
        clamped.angular.z = max(-self.max_wz, min(self.max_wz, float(msg.angular.z)))
        self._last_cmd = clamped
        self._last_cmd_at = time.monotonic()

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        if not msg.status:
            return
        values = {kv.key: kv.value for kv in msg.status[0].values}
        self._waiting_zero = (
            values.get("agent_connected") == "true"
            and values.get("stop_reason") == "WAITING_ZERO_CMD"
        )

    def _on_timer(self) -> None:
        if self._waiting_zero:
            self._pub.publish(Twist())
            return
        age = time.monotonic() - self._last_cmd_at
        if self._last_cmd_at > 0.0 and age <= self.timeout_s:
            self._pub.publish(self._last_cmd)
        else:
            self._pub.publish(Twist())


def main() -> None:
    rclpy.init()
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
