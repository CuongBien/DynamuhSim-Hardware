#!/usr/bin/env python3
"""E07.3A VO Quality Gate: filter unreliable /visual/odom frames before EKF."""

import json
import math
from pathlib import Path
import time
from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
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
        self.declare_parameter("offline_reorder", False)
        self.declare_parameter("offline_reorder_sec", 0.16)
        self.declare_parameter("offline_max_wall_wait_sec", 0.70)
        self.declare_parameter("offline_output_dir", "")
        self.offline_reorder = self.get_parameter("offline_reorder").value
        self.offline_window_ns = int(self.get_parameter("offline_reorder_sec").value * 1e9)
        self.offline_wait_ns = int(self.get_parameter("offline_max_wall_wait_sec").value * 1e9)
        self.offline_events = {}
        self.offline_last_stamp = 0
        self.imu_latest_stamp = 0
        self.offline_latency_ms = []
        self.offline_reasons = {}
        self.offline_status = None
        if self.offline_reorder:
            self.offline_status = self.create_publisher(DiagnosticArray, "/visual/replay_frame_status", 60)
            self.create_timer(0.02, self._offline_drain, clock=Clock(clock_type=ClockType.STEADY_TIME))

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
        # Store (arrival_wall_ns, stamp_ns) so delayed stamps are not evicted before /odom_info arrives
        self.recent_order: deque[tuple[int, int]] = deque()
        self.imu_buffer: deque[tuple[int, float]] = deque(maxlen=1000)  # 10 s at 100 Hz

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
        self.imu_latest_stamp = max(self.imu_latest_stamp, st_ns)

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

    def _prune_caches(self, arrival_wall_ns: int) -> None:
        cutoff = arrival_wall_ns - 500_000_000
        while self.recent_order and self.recent_order[0][0] < cutoff:
            _arr_ns, old_ns = self.recent_order.popleft()
            if old_ns in self.pending_odom and self.require_info:
                self.pending_odom.pop(old_ns, None)
                self.counts["rejected_no_info"] += 1
            self.pending_info.pop(old_ns, None)

    def _on_odom(self, msg: Odometry) -> None:
        self.counts["total_vo_frames"] += 1
        st_ns = stamp_to_ns(msg.header.stamp)
        if self.offline_reorder:
            self._offline_store(st_ns, odom=msg)
            return
        if not self.require_info:
            self._evaluate(msg, None)
            return
        info = self.pending_info.pop(st_ns, None)
        if info is not None:
            self._evaluate(msg, info)
        else:
            now_wall_ns = time.monotonic_ns()
            self.pending_odom[st_ns] = msg
            self.recent_order.append((now_wall_ns, st_ns))
            self._prune_caches(now_wall_ns)

    def _on_info(self, msg: OdomInfo) -> None:
        if self.offline_reorder:
            self._offline_store(stamp_to_ns(msg.header.stamp), info=msg)
            return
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
            now_wall_ns = time.monotonic_ns()
            self.pending_info[st_ns] = msg
            self.recent_order.append((now_wall_ns, st_ns))
            self._prune_caches(now_wall_ns)

    def _offline_store(self, stamp: int, *, odom=None, info=None) -> None:
        if stamp <= self.offline_last_stamp:
            if odom is not None:
                self.counts["rejected_stale"] += 1
            return
        arrived, old_odom, old_info = self.offline_events.get(stamp, (time.monotonic_ns(), None, None))
        self.offline_events[stamp] = (
            arrived, odom if odom is not None else old_odom, info if info is not None else old_info,
        )
        self._offline_drain()

    def _offline_drain(self) -> None:
        while self.offline_events:
            st_ns = min(self.offline_events)
            arrival, odom, info = self.offline_events[st_ns]
            complete = (info is not None and info.lost) or (
                odom is not None and (info is not None or not self.require_info)
            )
            if time.monotonic_ns() - arrival < self.offline_wait_ns:
                if not complete or (self.require_imu and self.imu_latest_stamp < st_ns + self.offline_window_ns):
                    break
            del self.offline_events[st_ns]
            self.offline_last_stamp = st_ns
            if info is not None and info.lost:
                self.good_streak = 0
                self.need_warmup = True
                self.last_inliers = 0
                self.counts["rejected_lost"] += 1
                self._set_state(False, "INFO_LOST")
            elif not complete:
                self.good_streak = 0
                self.need_warmup = True
                self.counts["rejected_no_info"] += 1
                self._set_state(False, "INCOMPLETE_VO_PAIR")
            else:
                self._evaluate(odom, info)
            clock = self.get_clock().now().nanoseconds
            if clock > 0:
                self.offline_latency_ms.append((clock - st_ns) / 1e6)
            reason = self.last_reason
            self.offline_reasons[reason] = self.offline_reasons.get(reason, 0) + 1
            arr = DiagnosticArray()
            arr.header = (odom if odom is not None else info).header
            status = DiagnosticStatus()
            status.name = "vo_replay_frame"
            status.level = DiagnosticStatus.OK if self.last_gate_ok else DiagnosticStatus.WARN
            status.message = reason
            arr.status.append(status)
            self.offline_status.publish(arr)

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
        # In offline mode, wait time is managed by the event buffer. A delayed
        # result still belongs to the original capture time.
        if not self.offline_reorder and (age_ns > self.max_age_ns or age_ns < -100_000_000):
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
            indices = range(36) if self.offline_reorder else range(0, 36, 7)
            for i in indices:
                tcov[i] *= self.twist_cov_scale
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
        self._prune_caches(time.monotonic_ns())
        self._publish_status()


    def close(self) -> None:
        output_dir = self.get_parameter("offline_output_dir").value
        if not self.offline_reorder or not output_dir:
            return
        values = sorted(self.offline_latency_ms)
        result = {
            **self.counts,
            "frame_status_counts": self.offline_reasons,
            "latency_ms": {key: values[int((len(values) - 1) * q)]
                           for key, q in (("p50", .5), ("p95", .95), ("max", 1.0))} if values else None,
            "pending_at_shutdown": len(self.offline_events),
        }
        path = Path(output_dir)
        path.mkdir(parents=True, exist_ok=True)
        (path / "vo_replay_stats.json").write_text(json.dumps(result, indent=2) + "\n")


def main() -> None:
    rclpy.init()
    node = VoQualityGateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
