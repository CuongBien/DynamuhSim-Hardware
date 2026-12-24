#!/usr/bin/env python3
"""Watch live D1 health and, when enabled, own the continuous odometry TF."""
from __future__ import annotations

from collections import Counter, deque
import math
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster

from dynamuhsim_odometry.adaptive_icp import between, rotation, wrap
from dynamuhsim_odometry.adaptive_timing import Timeline, stamp_ns
from dynamuhsim_odometry.continuity import ContinuousOdometry, interpolate_pose
from dynamuhsim_odometry.frontend import planar_covariance, ros_covariance, twist_vector


def pose_from(msg: Odometry) -> np.ndarray:
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
        raise ValueError("Non-finite odometry pose")
    if abs(q.x**2 + q.y**2 + q.z**2 + q.w**2 - 1.0) > 0.02:
        raise ValueError("Invalid odometry quaternion")
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return np.array((p.x, p.y, yaw))


class OdometrySupervisor(Node):
    def __init__(self) -> None:
        super().__init__("odometry_health_supervisor")
        params = {
            "mode": "shadow", "prefer_adaptive": True, "scan_topic": "/scan",
            "adaptive_topic": "/odometry/adaptive", "adaptive_diag_topic": "/odometry/adaptive/diagnostics",
            "ekf_topic": "/odometry/filtered", "output_topic": "/odometry/filtered",
            "status_topic": "/odometry/health", "odom_frame": "odom",
            "adaptive_frame": "adaptive_odom", "base_frame": "base_footprint",
            "scan_timeout_s": 0.30, "ekf_timeout_s": 0.20, "adaptive_timeout_s": 0.35,
            "motion_inputs_timeout_s": 0.35,
            "max_scan_age_s": 0.25, "max_compute_ms": 120.0, "min_healthy_scans": 5,
            "max_alignment_m": 0.18, "max_alignment_rad": 0.22,
            "jump_m": 0.10, "jump_rad": 0.15,
            "correction_mps": 0.14, "correction_radps": 0.25,
            "max_speed_mps": 1.25, "max_speed_radps": 1.50,
        }
        self.settings = {name: self.declare_parameter(name, value).value for name, value in params.items()}
        self.mode = self.settings["mode"]
        if self.mode not in ("shadow", "active"):
            raise ValueError("Supervisor mode must be shadow or active")
        self.active = self.mode == "active"
        if self.active and self.settings["ekf_topic"] == self.settings["output_topic"]:
            raise ValueError("Active supervisor requires distinct input and output odometry topics")
        self.ekf_history = Timeline(150)  # 3 s at 50 Hz
        self.pending_odom = Timeline(12)
        self.pending_status = Timeline(12)
        self.motion = ContinuousOdometry()
        self.ekf_stamp = 0
        self.lidar_stamp = 0
        self.lidar_packet_wall = 0
        self.ekf_wall = 0
        self.wheel_stamp = self.imu_stamp = 0
        self.wheel_wall = self.imu_wall = 0
        self.last_sample_stamp = 0
        self.last_sample_wall = 0
        self.previous_pair: tuple[np.ndarray, np.ndarray] | None = None
        self.adaptive_cov: np.ndarray | None = None
        self.correction_cov = np.zeros((3, 3))
        self.streak = 0
        self.state = "waiting_for_inputs"
        self.counters = Counter()
        self.latency = deque(maxlen=300)
        self.compute = deque(maxlen=300)
        self.input_periods = deque(maxlen=300)
        self.output_periods = deque(maxlen=300)
        self.previous_output_stamp = 0

        self.status_pub = self.create_publisher(DiagnosticArray, self.settings["status_topic"], 10)
        self.output_pub = self.create_publisher(Odometry, self.settings["output_topic"], 10) if self.active else None
        self.tf = TransformBroadcaster(self) if self.active else None
        self.create_subscription(LaserScan, self.settings["scan_topic"], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.settings["ekf_topic"], self.on_ekf, 10)
        self.create_subscription(Odometry, "/wheel/odom", self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, "/dynamuhsim/imu/data_raw", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.settings["adaptive_topic"], self.on_adaptive, 10)
        self.create_subscription(DiagnosticArray, self.settings["adaptive_diag_topic"], self.on_diagnostic, 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self.check, clock=steady)
        self.create_timer(0.20, self.publish_health, clock=steady)
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.get_logger().info(f"Odometry health supervisor ready ({self.mode})")

    def validate_parameters(self, parameters: list[Parameter]) -> SetParametersResult:
        if any(p.name != "prefer_adaptive" or p.type_ != Parameter.Type.BOOL for p in parameters):
            return SetParametersResult(successful=False, reason="Only prefer_adaptive (bool) can change live")
        return SetParametersResult(successful=True)

    def ns(self, key: str) -> int:
        return int(self.settings[key] * 1e9)

    def fresh(self, stamp: int, wall: int, timeout_ns: int) -> bool:
        age = self.get_clock().now().nanoseconds - stamp
        return stamp > 0 and -50_000_000 <= age <= timeout_ns and time.monotonic_ns() - wall <= timeout_ns

    def on_scan(self, msg: LaserScan) -> None:
        self.lidar_packet_wall = time.monotonic_ns()
        stamp = stamp_ns(msg.header.stamp)
        if stamp > self.lidar_stamp:
            self.lidar_stamp = stamp

    def on_wheel(self, msg: Odometry) -> None:
        stamp = stamp_ns(msg.header.stamp)
        if stamp > self.wheel_stamp and np.isfinite(twist_vector(msg)).all():
            self.wheel_stamp, self.wheel_wall = stamp, time.monotonic_ns()

    def on_imu(self, msg: Imu) -> None:
        stamp = stamp_ns(msg.header.stamp)
        if stamp > self.imu_stamp and math.isfinite(msg.angular_velocity.z):
            self.imu_stamp, self.imu_wall = stamp, time.monotonic_ns()

    def motion_inputs_fresh(self) -> bool:
        timeout = self.ns("motion_inputs_timeout_s")
        return (self.fresh(self.wheel_stamp, self.wheel_wall, timeout)
                or self.fresh(self.imu_stamp, self.imu_wall, timeout))

    def on_ekf(self, msg: Odometry) -> None:
        if msg.header.frame_id != self.settings["odom_frame"] or msg.child_frame_id != self.settings["base_frame"]:
            self.fail("invalid_ekf_frame")
            return
        stamp = stamp_ns(msg.header.stamp)
        if stamp <= self.ekf_stamp or not self.fresh(stamp, time.monotonic_ns(), self.ns("ekf_timeout_s")):
            self.counters["ekf_stamp_rejected"] += 1
            return
        try:
            pose = pose_from(msg)
            cov = planar_covariance(msg.pose.covariance)
            if not np.isfinite(twist_vector(msg)).all():
                raise ValueError("Invalid EKF twist")
        except ValueError:
            self.fail("invalid_ekf")
            return

        if not self.motion_inputs_fresh():
            self.fail("motion_inputs_stale")
            return
        if not self.get_parameter("prefer_adaptive").value:
            if self.state in ("adaptive", "warming_up", "shadow_healthy"):
                self.fail("ekf_selected")
        else:
            failure = self.input_failure()
            if failure:
                self.fail(failure)
        dt = (stamp - self.ekf_stamp) / 1e9
        good = self.motion.advance(
            pose, dt, correction_mps=self.settings["correction_mps"],
            correction_radps=self.settings["correction_radps"],
            max_gap_s=self.settings["ekf_timeout_s"], max_speed_mps=self.settings["max_speed_mps"],
            max_speed_radps=self.settings["max_speed_radps"],
        )
        self.ekf_stamp = stamp
        self.ekf_wall = time.monotonic_ns()
        if not good:
            self.ekf_history = Timeline(150)  # 3 s at 50 Hz
            self.fail("ekf_discontinuity")
        self.ekf_history.put(stamp, pose)
        if self.active:
            self.publish_selected(msg, pose, cov)

    def on_adaptive(self, msg: Odometry) -> None:
        stamp = stamp_ns(msg.header.stamp)
        if stamp > self.last_sample_stamp:
            self.pending_odom.put(stamp, msg)

    def on_diagnostic(self, msg: DiagnosticArray) -> None:
        stamp = stamp_ns(msg.header.stamp)
        if stamp <= self.last_sample_stamp:
            return
        for status in msg.status:
            if status.name == "adaptive_odometry":
                self.pending_status.put(stamp, status)
                break

    def input_failure(self) -> str | None:
        if not self.motion_inputs_fresh():
            return "motion_inputs_stale"
        if not self.fresh(self.ekf_stamp, self.ekf_wall, self.ns("ekf_timeout_s")):
            return "ekf_stale"
        if time.monotonic_ns() - self.lidar_packet_wall > self.ns("scan_timeout_s"):
            return "lidar_missing"
        if not self.fresh(self.lidar_stamp, self.lidar_packet_wall, self.ns("scan_timeout_s")):
            return "lidar_stale"
        if not self.fresh(self.last_sample_stamp, self.last_sample_wall, self.ns("adaptive_timeout_s")):
            return "adaptive_stale"
        return None

    def fail(self, reason: str) -> None:
        if self.state != reason:
            self.counters[reason] += 1
            self.state = reason
        self.streak = 0
        self.previous_pair = None
        self.motion.fallback()

    def check(self) -> None:
        # Diagnostic and odometry are separate DDS streams. Pair by the scan stamp.
        while self.pending_status.stamps:
            stamp = self.pending_status.stamps[0]
            info = self.pending_status.values[0]
            i = self.pending_odom.nearest_index(stamp)
            msg = self.pending_odom.values[i] if i is not None and self.pending_odom.stamps[i] == stamp else None
            age_ns = self.get_clock().now().nanoseconds - stamp
            if msg is None and info.message == "matched" and age_ns <= self.ns("max_scan_age_s"):
                break
            ekf_at_scan = interpolate_pose(self.ekf_history, stamp, self.ns("ekf_timeout_s"))
            if (info.message == "matched" and ekf_at_scan is None and stamp > self.ekf_stamp
                    and age_ns <= self.ns("max_scan_age_s")):
                break
            self.pending_status.pop(0)
            if msg is not None:
                self.pending_odom.pop(i)
            self.evaluate(stamp, msg, info, ekf_at_scan, age_ns)
        failure = self.input_failure()
        if failure:
            self.fail(failure)

    def evaluate(self, stamp: int, msg, info: DiagnosticStatus, ekf_at_scan, age_ns: int) -> None:
        if self.last_sample_stamp:
            self.input_periods.append((stamp - self.last_sample_stamp) / 1e9)
        self.last_sample_stamp, self.last_sample_wall = stamp, time.monotonic_ns()
        timing = {item.key: item.value for item in info.values}
        compute = float(timing.get("compute_ms", "nan"))
        latency = float(timing.get("scan_to_output_ms", "nan"))
        if math.isfinite(compute):
            self.compute.append(compute)
        if math.isfinite(latency):
            self.latency.append(latency)

        if not self.get_parameter("prefer_adaptive").value:
            self.fail("ekf_selected")
            return
        if info.level != DiagnosticStatus.OK or info.message != "matched":
            self.fail(info.message)
            return
        if age_ns > self.ns("max_scan_age_s") or age_ns < -50_000_000:
            self.fail("adaptive_late")
            return
        if not math.isfinite(compute) or compute > self.settings["max_compute_ms"]:
            self.fail("frontend_slow")
            return
        if timing.get("prior") != "wheel_imu_prior" or ekf_at_scan is None or msg is None:
            self.fail("incomplete_motion_prior")
            return
        if (msg.header.frame_id != self.settings["adaptive_frame"]
                or msg.child_frame_id != self.settings["base_frame"]):
            self.fail("invalid_adaptive_frame")
            return
        try:
            adaptive = pose_from(msg)
            self.adaptive_cov = planar_covariance(msg.pose.covariance)
        except ValueError:
            self.fail("invalid_adaptive")
            return
        if self.previous_pair is not None:
            prev_adaptive, prev_ekf = self.previous_pair
            a_delta = between(prev_adaptive, adaptive)
            e_delta = between(prev_ekf, ekf_at_scan)
            if (np.linalg.norm(a_delta[:2] - e_delta[:2]) > self.settings["jump_m"]
                    or abs(wrap(a_delta[2] - e_delta[2])) > self.settings["jump_rad"]):
                self.counters["pose_jumps"] += 1
                self.fail("pose_jump")
                return
        self.previous_pair = adaptive, ekf_at_scan
        self.streak += 1
        self.counters["healthy_matches"] += 1
        if self.streak < self.settings["min_healthy_scans"]:
            self.state = "warming_up"
            return
        if self.active and not self.motion.set_adaptive(
            adaptive, ekf_at_scan, self.settings["max_alignment_m"], self.settings["max_alignment_rad"],
        ):
            self.fail("alignment_limit")
            return
        self.state = "adaptive" if self.active else "shadow_healthy"

    def publish_selected(self, msg: Odometry, ekf_pose: np.ndarray, ekf_cov: np.ndarray) -> None:
        pose = self.motion.pose
        assert pose is not None and self.tf is not None and self.output_pub is not None
        rot = np.eye(3)
        rot[:2, :2] = rotation(pose[2] - ekf_pose[2])
        if self.motion.anchor is not None and self.adaptive_cov is not None:
            adaptive_rot = np.eye(3)
            adaptive_rot[:2, :2] = rotation(self.motion.anchor[1][2] - self.motion.anchor[0][2])
            self.correction_cov = adaptive_rot @ self.adaptive_cov @ adaptive_rot.T
        msg.pose.covariance = ros_covariance(rot @ ekf_cov @ rot.T + self.correction_cov)
        msg.pose.pose.position.x, msg.pose.pose.position.y = map(float, pose[:2])
        msg.pose.pose.position.z = 0.0
        q = msg.pose.pose.orientation
        q.x = q.y = 0.0
        q.z, q.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        tf = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
        tf.transform.translation.x, tf.transform.translation.y = map(float, pose[:2])
        tf.transform.rotation = q
        self.tf.sendTransform(tf)
        self.output_pub.publish(msg)
        if self.previous_output_stamp:
            self.output_periods.append((self.ekf_stamp - self.previous_output_stamp) / 1e9)
        self.previous_output_stamp = self.ekf_stamp

    def publish_health(self) -> None:
        source = "adaptive" if self.state == "adaptive" else "ekf"
        if self.state in ("ekf_stale", "motion_inputs_stale"):
            source = "unavailable"
        status = DiagnosticStatus(name="odometry_health", message=self.state)
        status.level = (DiagnosticStatus.OK if self.state in ("adaptive", "shadow_healthy", "ekf_selected")
                        else DiagnosticStatus.WARN)
        now = self.get_clock().now()
        values = {
            "mode": self.mode, "selected_source": source, "healthy_streak": self.streak,
            "ekf_age_ms": round((now.nanoseconds - self.ekf_stamp) / 1e6, 1) if self.ekf_stamp else "unavailable",
            "lidar_age_ms": round((now.nanoseconds - self.lidar_stamp) / 1e6, 1) if self.lidar_stamp else "unavailable",
            "frontend_compute_p95_ms": round(float(np.percentile(self.compute, 95)), 1) if self.compute else "unavailable",
            "scan_to_adaptive_p95_ms": round(float(np.percentile(self.latency, 95)), 1) if self.latency else "unavailable",
            "adaptive_hz": round(1 / float(np.mean(self.input_periods)), 2) if self.input_periods else "unavailable",
            "output_hz": round(1 / float(np.mean(self.output_periods)), 2) if self.output_periods else "unavailable",
            **self.counters,
        }
        status.values = [KeyValue(key=key, value=str(value)) for key, value in values.items()]
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = now.to_msg()
        self.status_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = OdometrySupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
