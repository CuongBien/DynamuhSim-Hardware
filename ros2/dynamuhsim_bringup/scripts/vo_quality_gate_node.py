#!/usr/bin/env python3
"""E07.3A VO Quality Gate: filter unreliable /visual/odom frames before EKF."""

import math
from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rtabmap_msgs.msg import OdomInfo


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class VoQualityGateNode(Node):
    """Gate /visual/odom using timestamp, covariance, twist, and /odom_info checks."""

    def __init__(self) -> None:
        super().__init__("vo_quality_gate_node")
        self.declare_parameter("input_odom_topic", "/visual/odom")
        self.declare_parameter("input_info_topic", "/odom_info")
        self.declare_parameter("output_odom_topic", "/visual/odom_validated")
        self.declare_parameter("status_topic", "/visual/quality_gate_status")
        self.declare_parameter("require_odom_info", True)
        self.declare_parameter("min_inliers", 40)
        self.declare_parameter("max_age_sec", 0.35)
        self.declare_parameter("max_pose_cov", 1.0)
        self.declare_parameter("max_twist_cov", 1.0)
        self.declare_parameter("max_linear_speed", 1.20)
        self.declare_parameter("max_angular_speed", 0.65)
        self.declare_parameter("recovery_warmup_frames", 2)
        self.declare_parameter("gap_reset_sec", 0.50)
        self.declare_parameter("twist_cov_scale", 1.0)

        self.require_info = bool(self.get_parameter("require_odom_info").value)
        self.min_inliers = int(self.get_parameter("min_inliers").value)
        self.max_age_ns = int(float(self.get_parameter("max_age_sec").value) * 1e9)
        self.max_pose_cov = float(self.get_parameter("max_pose_cov").value)
        self.max_twist_cov = float(self.get_parameter("max_twist_cov").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.recovery_warmup = int(self.get_parameter("recovery_warmup_frames").value)
        self.gap_reset_ns = int(float(self.get_parameter("gap_reset_sec").value) * 1e9)
        self.twist_cov_scale = float(self.get_parameter("twist_cov_scale").value)

        self.pub_odom = self.create_publisher(
            Odometry, str(self.get_parameter("output_odom_topic").value), 10
        )
        self.pub_status = self.create_publisher(
            DiagnosticArray, str(self.get_parameter("status_topic").value), 10
        )

        self.pending_odom: dict[int, Odometry] = {}
        self.pending_info: dict[int, OdomInfo] = {}
        self.recent_order: deque[int] = deque()

        self.last_valid_stamp_ns: int | None = None
        self.good_streak = 0
        self.need_warmup = True
        self.last_gate_ok: bool | None = None
        self.last_reason = "INIT"

        self.counts = {
            "accepted": 0,
            "rejected_lost": 0,
            "rejected_low_inliers": 0,
            "rejected_high_cov": 0,
            "rejected_stale": 0,
            "rejected_nonfinite": 0,
            "rejected_speed": 0,
            "rejected_warmup": 0,
            "rejected_no_info": 0,
        }

        self.create_subscription(
            Odometry, str(self.get_parameter("input_odom_topic").value), self._on_odom, 20
        )
        self.create_subscription(
            OdomInfo, str(self.get_parameter("input_info_topic").value), self._on_info, 20
        )
        self.create_timer(1.0, self._on_timer)

        self.get_logger().info(
            f"VO Quality Gate ready (min_inliers={self.min_inliers}, max_age={self.max_age_ns/1e9:.2f}s, "
            f"max_wz={self.max_angular_speed:.2f} rad/s, warmup={self.recovery_warmup})"
        )

    def _prune_caches(self, now_ns: int) -> None:
        cutoff = now_ns - 500_000_000
        while self.recent_order and self.recent_order[0] < cutoff:
            old_ns = self.recent_order.popleft()
            if old_ns in self.pending_odom and self.require_info:
                self.pending_odom.pop(old_ns, None)
                self.counts["rejected_no_info"] += 1
            self.pending_info.pop(old_ns, None)

    def _on_odom(self, msg: Odometry) -> None:
        st_ns = stamp_to_ns(msg.header.stamp)
        if not self.require_info:
            self._evaluate(msg, None)
            return
        info = self.pending_info.pop(st_ns, None)
        if info is not None:
            self._evaluate(msg, info)
        else:
            self.pending_odom[st_ns] = msg
            self.recent_order.append(st_ns)
            self._prune_caches(self.get_clock().now().nanoseconds)

    def _on_info(self, msg: OdomInfo) -> None:
        if msg.lost:
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_lost"] += 1
            self._set_state(False, "INFO_LOST")
        st_ns = stamp_to_ns(msg.header.stamp)
        odom = self.pending_odom.pop(st_ns, None)
        if odom is not None:
            if not msg.lost:
                self._evaluate(odom, msg)
        elif not msg.lost:
            self.pending_info[st_ns] = msg
            self.recent_order.append(st_ns)
            self._prune_caches(self.get_clock().now().nanoseconds)

    def _set_state(self, ok: bool, reason: str) -> None:
        if self.last_gate_ok != ok or (not ok and self.last_reason != reason):
            self.last_gate_ok = ok
            self.last_reason = reason
            self._publish_status()
            if ok:
                self.get_logger().info(f"VO gate ACCEPTED ({reason})")
            else:
                self.get_logger().warn(f"VO gate REJECTING ({reason})")

    def _evaluate(self, msg: Odometry, info: OdomInfo | None) -> None:
        now_ns = self.get_clock().now().nanoseconds
        st_ns = stamp_to_ns(msg.header.stamp)

        # 1. Finite check
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        vals = (
            p.x, p.y, p.z, q.x, q.y, q.z, q.w,
            tw.linear.x, tw.linear.y, tw.linear.z,
            tw.angular.x, tw.angular.y, tw.angular.z,
            msg.pose.covariance[0], msg.pose.covariance[7], msg.pose.covariance[35],
            msg.twist.covariance[0], msg.twist.covariance[7], msg.twist.covariance[35],
        )
        if not all(math.isfinite(v) for v in vals):
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_nonfinite"] += 1
            self._set_state(False, "NONFINITE")
            return

        # 2. Timestamp validity and age check
        if st_ns <= 0 or (self.last_valid_stamp_ns is not None and st_ns <= self.last_valid_stamp_ns):
            self.counts["rejected_stale"] += 1
            self._set_state(False, "NON_MONOTONIC_STAMP")
            return
        age_ns = now_ns - st_ns
        if age_ns > self.max_age_ns or age_ns < -100_000_000:
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_stale"] += 1
            self._set_state(False, f"STALE_AGE_{age_ns/1e9:.2f}s")
            return

        # 3. Info quality check
        if info is not None:
            if info.lost:
                self.good_streak = 0
                self.need_warmup = True
                self.counts["rejected_lost"] += 1
                self._set_state(False, "LOST")
                return
            if info.inliers < self.min_inliers:
                self.good_streak = 0
                self.need_warmup = True
                self.counts["rejected_low_inliers"] += 1
                self._set_state(False, f"LOW_INLIERS_{info.inliers}")
                return

        # 4. Covariance check (rejects RTAB-Map reset spike std_dev=99.995 -> cov=9999)
        pcov0, tcov0 = float(msg.pose.covariance[0]), float(msg.twist.covariance[0])
        if (
            pcov0 <= 0.0
            or tcov0 <= 0.0
            or pcov0 > self.max_pose_cov
            or tcov0 > self.max_twist_cov
        ):
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_high_cov"] += 1
            self._set_state(False, f"BAD_COV_p{pcov0:.3g}_t{tcov0:.3g}")
            return

        # 5. Physical twist sanity check
        lin_spd = math.hypot(tw.linear.x, tw.linear.y)
        if lin_spd > self.max_linear_speed or abs(tw.angular.z) > self.max_angular_speed:
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_speed"] += 1
            self._set_state(False, f"SPEED_v{lin_spd:.2f}_w{tw.angular.z:.2f}")
            return

        # 6. Gap / recovery warmup check
        if self.last_valid_stamp_ns is not None and (st_ns - self.last_valid_stamp_ns) > self.gap_reset_ns:
            self.good_streak = 0
            self.need_warmup = True

        self.last_valid_stamp_ns = st_ns
        self.good_streak += 1
        if self.need_warmup and self.good_streak <= self.recovery_warmup:
            self.counts["rejected_warmup"] += 1
            self._set_state(False, f"WARMUP_{self.good_streak}/{self.recovery_warmup}")
            return

        self.need_warmup = False
        self.counts["accepted"] += 1

        out_msg = Odometry()
        out_msg.header = msg.header
        out_msg.child_frame_id = msg.child_frame_id
        out_msg.pose = msg.pose
        out_msg.twist = msg.twist
        if self.twist_cov_scale != 1.0:
            tcov = list(out_msg.twist.covariance)
            for idx in (0, 7, 14, 21, 28, 35):
                tcov[idx] *= self.twist_cov_scale
            out_msg.twist.covariance = tcov

        self.pub_odom.publish(out_msg)
        self._set_state(True, "OK")

    def _publish_status(self) -> None:
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = "vo_quality_gate"
        st.level = DiagnosticStatus.OK if self.last_gate_ok else DiagnosticStatus.WARN
        st.message = self.last_reason
        st.values = [
            KeyValue(key="gate_ok", value="true" if self.last_gate_ok else "false"),
            KeyValue(key="good_streak", value=str(self.good_streak)),
            *[KeyValue(key=k, value=str(v)) for k, v in self.counts.items()],
        ]
        arr.status.append(st)
        self.pub_status.publish(arr)

    def _on_timer(self) -> None:
        self._prune_caches(self.get_clock().now().nanoseconds)
        self._publish_status()


def main() -> None:
    rclpy.init()
    node = VoQualityGateNode()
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
