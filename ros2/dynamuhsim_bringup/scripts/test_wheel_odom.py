#!/usr/bin/env python3
"""Bounded, low-speed physical odometry test runner for DynamuhSim."""

import argparse
import math
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

PRESETS = {
    "stationary": (0.0, 0.0, 0.0, 5.0),
    "forward": (0.35, 0.0, 0.0, 1.8),
    "backward": (-0.35, 0.0, 0.0, 1.8),
    "strafe_left": (0.0, 0.55, 0.0, 1.5),
    "strafe_right": (0.0, -0.55, 0.0, 1.5),
    "rotate_left": (0.0, 0.0, 2.5, 1.5),
    "rotate_right": (0.0, 0.0, -2.5, 1.5),
}


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def quat_to_yaw(qz: float, qw: float) -> float:
    return 2.0 * math.atan2(qz, qw)


class WheelOdomTester(Node):
    """Send bounded /dynamuhsim/cmd_vel pulses and log /wheel/odom displacement."""

    def __init__(self) -> None:
        super().__init__("wheel_odom_tester")
        be_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(Twist, "/dynamuhsim/cmd_vel", be_qos)
        self.odom: Odometry | None = None
        self.diag: dict[str, str] = {}
        self.create_subscription(Odometry, "/wheel/odom", self._on_odom, 10)
        self.create_subscription(DiagnosticArray, "/dynamuhsim/diagnostics", self._on_diag, be_qos)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _on_diag(self, msg: DiagnosticArray) -> None:
        if msg.status:
            self.diag = {kv.key: kv.value for kv in msg.status[0].values}

    def pose_tuple(self) -> tuple[float, float, float]:
        assert self.odom is not None
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        return float(p.x), float(p.y), quat_to_yaw(float(q.z), float(q.w))

    def send_twist(self, vx: float, vy: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        self.pub.publish(msg)

    def spin_wait(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_ready(self, timeout_s: float = 10.0) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom is not None and self.diag.get("agent_connected") == "true":
                return True
        return False

    def unlock_zero(self, timeout_s: float = 2.0) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and rclpy.ok():
            self.send_twist(0.0, 0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.diag.get("stop_reason") != "WAITING_ZERO_CMD":
                return True
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description="Bounded low-speed /wheel/odom test runner.")
    parser.add_argument("--mode", choices=sorted(PRESETS.keys()), required=True)
    parser.add_argument("--vx", type=float, default=None)
    parser.add_argument("--vy", type=float, default=None)
    parser.add_argument("--wz", type=float, default=None)
    parser.add_argument("--duration", type=float, default=None, help="Bounded run duration (max 8.0 s)")
    parser.add_argument("--rate", type=float, default=20.0, help="Publish rate in Hz (default 20)")
    args = parser.parse_args()

    def_vx, def_vy, def_wz, def_dur = PRESETS[args.mode]
    vx = def_vx if args.vx is None else args.vx
    vy = def_vy if args.vy is None else args.vy
    wz = def_wz if args.wz is None else args.wz
    duration = def_dur if args.duration is None else args.duration
    if duration <= 0.0 or duration > 8.0:
        sys.stderr.write("Refusing unsafe duration: must be in (0.0, 8.0] seconds.\n")
        return 2

    rclpy.init()
    node = WheelOdomTester()
    try:
        if not node.wait_ready():
            sys.stderr.write("Timeout waiting for /wheel/odom and /dynamuhsim/diagnostics.\n")
            return 1

        if args.mode != "stationary":
            if not node.unlock_zero():
                sys.stderr.write(f"Could not unlock WAITING_ZERO_CMD (diag={node.diag}).\n")
                return 1
            node.spin_wait(0.2)

        x0, y0, yaw0 = node.pose_tuple()
        print(f"[START] mode={args.mode} cmd=({vx:+.2f}, {vy:+.2f}, {wz:+.2f}) dur={duration:.2f}s "
              f"pose=({x0:+.4f}, {y0:+.4f}, {math.degrees(yaw0):+.2f} deg)")

        if args.mode == "stationary":
            node.spin_wait(duration)
        else:
            period = 1.0 / max(10.0, args.rate)
            end = time.monotonic() + duration
            next_pub = time.monotonic()
            mid_diag: dict[str, str] | None = None
            while time.monotonic() < end and rclpy.ok():
                now = time.monotonic()
                if now >= next_pub:
                    node.send_twist(vx, vy, wz)
                    next_pub = now + period
                if mid_diag is None and (end - now) < (duration * 0.4):
                    mid_diag = dict(node.diag)
                rclpy.spin_once(node, timeout_sec=0.01)
            stop_end = time.monotonic() + 0.4
            while time.monotonic() < stop_end and rclpy.ok():
                node.send_twist(0.0, 0.0, 0.0)
                rclpy.spin_once(node, timeout_sec=0.04)
                time.sleep(0.04)
            node.spin_wait(0.6)
            if mid_diag:
                pwms = [mid_diag.get(f"applied_pwm_{w}", "?") for w in ("FL", "FR", "RL", "RR")]
                print(f"[MID]   stop={mid_diag.get('stop_reason')} pwm={pwms} enc={mid_diag.get('encoder_available')}")
            end_pwms = [node.diag.get(f"applied_pwm_{w}", "?") for w in ("FL", "FR", "RL", "RR")]
            print(f"[AFTER] stop={node.diag.get('stop_reason')} pwm={end_pwms} enc={node.diag.get('encoder_available')}")

        x1, y1, yaw1 = node.pose_tuple()
        dx = x1 - x0
        dy = y1 - y0
        dyaw = wrap_angle(yaw1 - yaw0)
        d_fwd = math.cos(yaw0) * dx + math.sin(yaw0) * dy
        d_left = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
        dist = math.hypot(dx, dy)
        print(f"[END]   pose=({x1:+.4f}, {y1:+.4f}, {math.degrees(yaw1):+.2f} deg)")
        print(f"[DELTA] world=(dx={dx:+.4f} m, dy={dy:+.4f} m, |d|={dist:.4f} m) "
              f"body=(fwd={d_fwd:+.4f} m, left={d_left:+.4f} m) dyaw={math.degrees(dyaw):+.2f} deg")
        return 0
    except KeyboardInterrupt:
        print("\nInterrupted; sending zero command.")
        return 130
    finally:
        for _ in range(5):
            if rclpy.ok():
                node.send_twist(0.0, 0.0, 0.0)
                time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
