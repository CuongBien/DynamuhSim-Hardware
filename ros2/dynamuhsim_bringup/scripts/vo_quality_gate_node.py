#!/usr/bin/env python3
"""E07.3A VO Quality Gate: filter unreliable /visual/odom frames before EKF."""

import math
from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import Imu


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class VoQualityGateNode(Node):
    """Gate /visual/odom using independent IMU wz, pose/twist cov (X,Y,Yaw), frame, and /odom_info."""

    def __init__(self) -> None:
        super().__init__("vo_quality_gate_node")
        self.declare_parameter("input_odom_topic", "/visual/odom")
        self.declare_parameter("input_info_topic", "/odom_info")
        self.declare_parameter("imu_topic", "/dynamuhsim/imu/data_raw")
        self.declare_parameter("output_odom_topic", "/visual/odom_validated")
        self.declare_parameter("status_topic", "/visual/quality_gate_status")
        self.declare_parameter("expected_frame_id", "vo_odom")
        self.declare_parameter("expected_child_frame_id", "base_link")
        self.declare_parameter("require_odom_info", True)
        self.declare_parameter("require_imu", True)
        self.declare_parameter("min_inliers", 40)
        self.declare_parameter("max_age_sec", 0.35)
        self.declare_parameter("imu_max_age_sec", 0.25)
        self.declare_parameter("imu_window_sec", 0.12)
        self.declare_parameter("max_pose_cov", 1.0)
        self.declare_parameter("max_twist_cov", 1.0)
        self.declare_parameter("max_linear_speed", 1.20)
        self.declare_parameter("max_angular_speed", 0.25)
        self.declare_parameter("recovery_warmup_frames", 2)
        self.declare_parameter("gap_reset_sec", 0.50)
        self.declare_parameter("twist_cov_scale", 1.0)
        self.declare_parameter("min_twist_cov_x", 0.003)
        self.declare_parameter("min_twist_cov_y", 0.03)
        self.declare_parameter("min_twist_cov_yaw", 0.05)

        self.expected_frame_id = str(self.get_parameter("expected_frame_id").value).strip()
        self.expected_child_frame_id = str(self.get_parameter("expected_child_frame_id").value).strip()
        self.require_info = bool(self.get_parameter("require_odom_info").value)
        self.require_imu = bool(self.get_parameter("require_imu").value)
        self.min_inliers = int(self.get_parameter("min_inliers").value)
        self.max_age_ns = int(float(self.get_parameter("max_age_sec").value) * 1e9)
        self.imu_max_age_ns = int(float(self.get_parameter("imu_max_age_sec").value) * 1e9)
        self.imu_window_ns = int(float(self.get_parameter("imu_window_sec").value) * 1e9)
        self.max_pose_cov = float(self.get_parameter("max_pose_cov").value)
        self.max_twist_cov = float(self.get_parameter("max_twist_cov").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.recovery_warmup = int(self.get_parameter("recovery_warmup_frames").value)
        self.gap_reset_ns = int(float(self.get_parameter("gap_reset_sec").value) * 1e9)
        self.twist_cov_scale = float(self.get_parameter("twist_cov_scale").value)
        self.min_twist_cov_x = float(self.get_parameter("min_twist_cov_x").value)
        self.min_twist_cov_y = float(self.get_parameter("min_twist_cov_y").value)
        self.min_twist_cov_yaw = float(self.get_parameter("min_twist_cov_yaw").value)

        self.pub_odom = self.create_publisher(
            Odometry, str(self.get_parameter("output_odom_topic").value), 10
        )
        self.pub_status = self.create_publisher(
            DiagnosticArray, str(self.get_parameter("status_topic").value), 10
        )

        self.pending_odom: dict[int, Odometry] = {}
        self.pending_info: dict[int, OdomInfo] = {}
        self.recent_order: deque[int] = deque()
        self.imu_buffer: deque[tuple[int, float]] = deque(maxlen=200)

        self.last_valid_stamp_ns: int | None = None
        self.good_streak = 0
        self.need_warmup = True
        self.last_gate_ok: bool | None = None
        self.last_reason = "INIT"
        self.last_imu_wz = 0.0
        self.last_inliers = 0

        self.counts = {
            "total_vo_frames": 0,
            "accepted": 0,
            "rejected_lost": 0,
            "rejected_low_inliers": 0,
            "rejected_high_cov": 0,
            "rejected_stale": 0,
            "rejected_nonfinite": 0,
            "rejected_bad_frame": 0,
            "rejected_speed": 0,
            "rejected_imu_wz": 0,
            "rejected_no_imu": 0,
            "rejected_warmup": 0,
            "rejected_no_info": 0,
        }

        be_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
        )
        self.create_subscription(
            Odometry, str(self.get_parameter("input_odom_topic").value), self._on_odom, 20
        )
        self.create_subscription(
            OdomInfo, str(self.get_parameter("input_info_topic").value), self._on_info, 20
        )
        self.create_subscription(
            Imu, str(self.get_parameter("imu_topic").value), self._on_imu, be_qos
        )
        self.create_timer(1.0, self._on_timer)

        self.get_logger().info(
            f"VO Quality Gate ready (min_inliers={self.min_inliers}, max_age={self.max_age_ns/1e9:.2f}s, "
            f"max_imu_wz={self.max_angular_speed:.2f} rad/s, warmup={self.recovery_warmup}, "
            f"frames={self.expected_frame_id}->{self.expected_child_frame_id})"
        )

    def _on_imu(self, msg: Imu) -> None:
        wz = float(msg.angular_velocity.z)
        if not math.isfinite(wz):
            return
        st_ns = stamp_to_ns(msg.header.stamp)
        if st_ns <= 0:
            st_ns = self.get_clock().now().nanoseconds
        self.imu_buffer.append((st_ns, wz))

    def _imu_wz_near(self, vo_stamp_ns: int) -> float | None:
        if not self.imu_buffer:
            return None
        win_lo = vo_stamp_ns - self.imu_window_ns
        win_hi = vo_stamp_ns + 50_000_000
        in_win = [abs(wz) for ts, wz in self.imu_buffer if win_lo <= ts <= win_hi]
        if in_win:
            return max(in_win)
        nearest_ts, nearest_wz = min(self.imu_buffer, key=lambda item: abs(item[0] - vo_stamp_ns))
        if abs(nearest_ts - vo_stamp_ns) <= self.imu_max_age_ns:
            return abs(nearest_wz)
        return None

    def _prune_caches(self, now_ns: int) -> None:
        cutoff = now_ns - 500_000_000
        while self.recent_order and self.recent_order[0] < cutoff:
            old_ns = self.recent_order.popleft()
            if old_ns in self.pending_odom and self.require_info:
                self.pending_odom.pop(old_ns, None)
                self.counts["rejected_no_info"] += 1
            self.pending_info.pop(old_ns, None)

    def _on_odom(self, msg: Odometry) -> None:
        self.counts["total_vo_frames"] += 1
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
            self.last_inliers = 0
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

        # 1. Frame & child_frame_id check (twist must be in child_frame_id=base_link per nav_msgs/Odometry)
        frame_id = msg.header.frame_id.strip()
        child_id = msg.child_frame_id.strip()
        if (self.expected_frame_id and frame_id != self.expected_frame_id) or (
            self.expected_child_frame_id and child_id != self.expected_child_frame_id
        ):
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_bad_frame"] += 1
            self._set_state(False, f"BAD_FRAME_{frame_id}->{child_id}")
            return

        # 2. Full finite check (pose, orientation, twist, and full 6x6 pose & twist covariances)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        if not (
            all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            and all(math.isfinite(v) for v in (tw.linear.x, tw.linear.y, tw.linear.z, tw.angular.x, tw.angular.y, tw.angular.z))
            and all(math.isfinite(v) for v in msg.pose.covariance)
            and all(math.isfinite(v) for v in msg.twist.covariance)
        ):
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_nonfinite"] += 1
            self._set_state(False, "NONFINITE")
            return

        # 3. Timestamp validity and age check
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

        # 4. Info quality check
        if info is not None:
            self.last_inliers = int(info.inliers)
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

        # 5. Covariance check for X (0), Y (7), Yaw (35) on both pose and twist
        pcov_x, pcov_y, pcov_yaw = float(msg.pose.covariance[0]), float(msg.pose.covariance[7]), float(msg.pose.covariance[35])
        tcov_x, tcov_y, tcov_yaw = float(msg.twist.covariance[0]), float(msg.twist.covariance[7]), float(msg.twist.covariance[35])
        if (
            pcov_x <= 0.0 or pcov_y <= 0.0 or pcov_yaw <= 0.0
            or pcov_x > self.max_pose_cov or pcov_y > self.max_pose_cov or pcov_yaw > self.max_pose_cov
            or tcov_x <= 0.0 or tcov_y <= 0.0 or tcov_yaw <= 0.0
            or tcov_x > self.max_twist_cov or tcov_y > self.max_twist_cov or tcov_yaw > self.max_twist_cov
        ):
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_high_cov"] += 1
            self._set_state(False, f"BAD_COV_tx{tcov_x:.3g}_ty{tcov_y:.3g}")
            return

        # 6. Independent IMU ICM-20948 angular velocity gate (matched to VO timestamp)
        imu_wz = self._imu_wz_near(st_ns)
        if imu_wz is None:
            if self.require_imu:
                self.good_streak = 0
                self.need_warmup = True
                self.counts["rejected_no_imu"] += 1
                self._set_state(False, "NO_FRESH_IMU")
                return
        else:
            self.last_imu_wz = imu_wz
            if imu_wz > self.max_angular_speed:
                self.good_streak = 0
                self.need_warmup = True
                self.counts["rejected_imu_wz"] += 1
                self._set_state(False, f"IMU_WZ_{imu_wz:.2f}")
                return

        # 7. Linear twist sanity check on VO vx, vy
        lin_spd = math.hypot(tw.linear.x, tw.linear.y)
        if lin_spd > self.max_linear_speed:
            self.good_streak = 0
            self.need_warmup = True
            self.counts["rejected_speed"] += 1
            self._set_state(False, f"LIN_SPD_{lin_spd:.2f}")
            return

        # 8. Gap / recovery warmup check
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
        tcov = list(out_msg.twist.covariance)
        if self.twist_cov_scale != 1.0:
            for idx in (0, 7, 14, 21, 28, 35):
                tcov[idx] *= self.twist_cov_scale
        tcov[0] = max(tcov[0], self.min_twist_cov_x)
        tcov[7] = max(tcov[7], self.min_twist_cov_y)
        tcov[35] = max(tcov[35], self.min_twist_cov_yaw)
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
        denom = max(1, self.counts["total_vo_frames"] + self.counts["rejected_lost"])
        acc_pct = 100.0 * self.counts["accepted"] / denom
        st.values = [
            KeyValue(key="gate_ok", value="true" if self.last_gate_ok else "false"),
            KeyValue(key="good_streak", value=str(self.good_streak)),
            KeyValue(key="acceptance_rate_pct", value=f"{acc_pct:.1f}"),
            KeyValue(key="last_imu_wz", value=f"{self.last_imu_wz:.3f}"),
            KeyValue(key="last_inliers", value=str(self.last_inliers)),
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
