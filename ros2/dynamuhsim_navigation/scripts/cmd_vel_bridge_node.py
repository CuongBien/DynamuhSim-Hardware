#!/usr/bin/env python3
"""Bridge Nav2 /cmd_vel -> /dynamuhsim/cmd_vel (Best Effort) and auto-unlock WAITING_ZERO_CMD."""

import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav2_msgs.msg import CollisionMonitorState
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
        self.declare_parameter("min_vx_active", 0.0)
        self.declare_parameter("min_vy_active", 0.0)
        self.declare_parameter("min_wz_active", 0.0)
        self.declare_parameter("vx_deadband", 0.03)
        self.declare_parameter("vy_deadband", 0.03)
        self.declare_parameter("wz_deadband", 0.08)
        self.declare_parameter("preserve_curvature", False)
        self.declare_parameter("forward_step_threshold", 0.0)
        self.declare_parameter("command_timeout_s", 0.25)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.allow_strafe = bool(self.get_parameter("allow_strafe").value)
        self.max_vx = float(self.get_parameter("max_vx").value)
        self.max_vy = float(self.get_parameter("max_vy").value)
        self.max_wz = float(self.get_parameter("max_wz").value)
        self.min_vx_active = float(self.get_parameter("min_vx_active").value)
        self.min_vy_active = float(self.get_parameter("min_vy_active").value)
        self.min_wz_active = float(self.get_parameter("min_wz_active").value)
        self.vx_deadband = float(self.get_parameter("vx_deadband").value)
        self.vy_deadband = float(self.get_parameter("vy_deadband").value)
        self.wz_deadband = float(self.get_parameter("wz_deadband").value)
        self.preserve_curvature = bool(self.get_parameter("preserve_curvature").value)
        self.forward_step_threshold = float(self.get_parameter("forward_step_threshold").value)
        self.timeout_s = float(self.get_parameter("command_timeout_s").value)

        self._last_cmd = Twist()
        self._last_cmd_at = 0.0
        self._waiting_zero = False
        self._cm_stop = False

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
        self.create_subscription(
            CollisionMonitorState,
            "/collision_monitor_state",
            self._on_collision_state,
            10,
        )
        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(
            f"cmd_vel_bridge ready ({self.get_parameter('in_topic').value} -> "
            f"{self.get_parameter('out_topic').value}, allow_strafe={self.allow_strafe})"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        vx, vy, wz = msg.linear.x, msg.linear.y, msg.angular.z
        if self._waiting_zero or not all(math.isfinite(value) for value in (vx, vy, wz)):
            self._last_cmd = Twist()
            self._last_cmd_at = 0.0
            return

        clamped = Twist()
        clamped.linear.x = max(-self.max_vx, min(self.max_vx, vx))
        clamped.linear.y = (
            max(-self.max_vy, min(self.max_vy, vy)) if self.allow_strafe else 0.0
        )
        clamped.angular.z = max(-self.max_wz, min(self.max_wz, wz))
        if self.forward_step_threshold > 0.0:
            # Compensate for the measured motor dead zone during a straight trial.
            clamped.linear.x = self.max_vx if vx >= self.forward_step_threshold else 0.0
        else:
            clamped.linear.x = 0.0 if abs(clamped.linear.x) < self.vx_deadband else clamped.linear.x
            clamped.linear.y = 0.0 if abs(clamped.linear.y) < self.vy_deadband else clamped.linear.y

            if not self._cm_stop:
                if (
                    clamped.linear.x != 0.0
                    and self.min_vx_active > 0.0
                    and abs(clamped.linear.x) < self.min_vx_active
                ):
                    target_vx = min(self.max_vx, self.min_vx_active)
                    if self.preserve_curvature and abs(clamped.linear.x) > 1e-6:
                        scale = target_vx / abs(clamped.linear.x)
                        if self.allow_strafe and clamped.linear.y != 0.0:
                            clamped.linear.y = max(
                                -self.max_vy, min(self.max_vy, clamped.linear.y * scale)
                            )
                        clamped.angular.z = max(
                            -self.max_wz, min(self.max_wz, clamped.angular.z * scale)
                        )
                    clamped.linear.x = math.copysign(target_vx, clamped.linear.x)

                if (
                    clamped.linear.x == 0.0
                    and clamped.linear.y != 0.0
                    and self.min_vy_active > 0.0
                    and abs(clamped.linear.y) < self.min_vy_active
                ):
                    target_vy = min(self.max_vy, self.min_vy_active)
                    if self.preserve_curvature and abs(clamped.linear.y) > 1e-6:
                        scale = target_vy / abs(clamped.linear.y)
                        clamped.angular.z = max(
                            -self.max_wz, min(self.max_wz, clamped.angular.z * scale)
                        )
                    clamped.linear.y = math.copysign(target_vy, clamped.linear.y)

                if self.min_wz_active > 0.0 and clamped.linear.x == 0.0 and clamped.linear.y == 0.0:
                    if abs(clamped.angular.z) >= self.wz_deadband:
                        mag = min(self.max_wz, max(abs(clamped.angular.z), self.min_wz_active))
                        clamped.angular.z = math.copysign(mag, clamped.angular.z)
                    else:
                        clamped.angular.z = 0.0
            elif clamped.linear.x == 0.0 and clamped.linear.y == 0.0 and abs(clamped.angular.z) < self.wz_deadband:
                clamped.angular.z = 0.0
        self._last_cmd = clamped
        self._last_cmd_at = time.monotonic()

    def _on_collision_state(self, msg: CollisionMonitorState) -> None:
        self._cm_stop = int(msg.action_type) in (1, 3)

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        if not msg.status:
            return
        values = {kv.key: kv.value for kv in msg.status[0].values}
        self._waiting_zero = (
            values.get("agent_connected") == "true"
            and values.get("stop_reason") == "WAITING_ZERO_CMD"
        )
        if self._waiting_zero:
            self._last_cmd = Twist()
            self._last_cmd_at = 0.0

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
