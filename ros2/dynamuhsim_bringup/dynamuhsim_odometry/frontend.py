#!/usr/bin/env python3
"""Standalone SE(2) LiDAR odometry for live sensors and bag replay."""
from __future__ import annotations

import csv
from dataclasses import fields
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from dynamuhsim_odometry.adaptive_icp import (
    IcpConfig, ReferenceScan, between, compose, compose_covariance, match_scan, rotation, scan_points, wrap,
)
from dynamuhsim_odometry.adaptive_timing import MotionSample, Timeline, odom_at, ready, stamp_ns


PLANAR = np.ix_((0, 1, 5), (0, 1, 5))


def planar_covariance(entries) -> np.ndarray:
    cov = np.asarray(entries, dtype=float).reshape(6, 6)[PLANAR]
    if not np.isfinite(cov).all() or np.any(np.diag(cov) <= 0):
        raise ValueError("Missing planar covariance")
    cov = (cov + cov.T) / 2
    var, axes = np.linalg.eigh(cov)
    if var[0] < -1e-6:
        raise ValueError("Non-PSD planar covariance")
    return (axes * np.maximum(var, 1e-6)) @ axes.T


def ros_covariance(cov: np.ndarray) -> list[float]:
    out = np.eye(6) * 1e3
    out[PLANAR] = cov
    return out.ravel().tolist()


def twist_vector(msg: Odometry) -> np.ndarray:
    t = msg.twist.twist
    return np.array((t.linear.x, t.linear.y, t.angular.z))


class AdaptiveOdometry(Node):
    def __init__(self) -> None:
        super().__init__("adaptive_odometry")
        params = {
            "mode": "d1", "online": False, "scan_topic": "/scan_slam", "slam_scan_topic": "/scan_adaptive",
            "scan_min_range_m": 0.12, "scan_max_range_m": 8.0,
            "publish_slam_scan": False, "publish_tf": False, "output_dir": "",
            "prior_topic": "/odometry/adaptive_prior", "base_frame": "base_footprint",
            "odom_frame": "odom", "prior_frame": "", "wheel_age_s": 0.22, "imu_age_s": 0.22,
            "online_wait_s": 0.020, "max_scan_age_s": 0.23, "online_prior_hold_s": 0.05,
            "vo_age_s": 0.25, "prior_gap_s": 0.14, "scan_wait_s": 0.65,
            "max_scan_wait_wall_s": 1.5, "keyframe_distance_m": 0.30,
            "keyframe_yaw_rad": 0.20, "keyframe_age_s": 2.0, "reset_after_failures": 5,
            "keyframe_min_overlap": 0.35,
        }
        self.settings = {k: self.declare_parameter(k, v).value for k, v in params.items()}
        self.config = IcpConfig(**{
            field.name: self.declare_parameter(field.name, field.default).value
            for field in fields(IcpConfig)
        })
        self.mode = self.settings["mode"]
        if self.mode not in ("d0", "d1", "d2"):
            raise ValueError(f"Invalid adaptive odometry mode {self.mode!r}")
        self.base_frame = self.settings["base_frame"]
        self.odom_frame = self.settings["odom_frame"]
        self.prior_frame = self.settings["prior_frame"] or self.odom_frame
        self.online = self.settings["online"]
        if self.online and (self.mode != "d1" or self.settings["publish_tf"] or self.settings["publish_slam_scan"]):
            raise ValueError("Online frontend requires D1 and leaves canonical TF to the odometry supervisor")
        self.scans = Timeline(1 if self.online else 80)
        self.wheel = Timeline(400)
        self.imu = Timeline(2000)  # 20 s at 100 Hz
        self.prior = Timeline(1000)  # 20 s at 50 Hz
        self.vo = Timeline(200)
        self.vo_status = Timeline(300)
        self.extrinsics: dict[str, np.ndarray] = {}

        self.reference: ReferenceScan | None = None
        self.reference_stamp = 0
        self.reference_pose = np.zeros(3)
        self.reference_cov = np.zeros((3, 3))
        self.prediction = np.zeros(3)
        self.prediction_cov = np.zeros((3, 3))
        self.pose = np.zeros(3)
        self.cov = np.diag((0.02**2, 0.02**2, 0.02**2))
        self.last_stamp = 0
        self.latest_scan_stamp = 0
        self.failures = 0
        self.counts = dict(received=0, published=0, matched=0, fallback=0, tf_missing=0,
                           invalid_stamp=0, stale_scan=0, queue_dropped=0, keyframes=0, vo_prior=0,
                           wheel_imu_prior=0, partial_prior=0, no_prior=0)
        self.output_dir = Path(self.settings["output_dir"]) if self.settings["output_dir"] else None
        self.csv_file = None
        if self.output_dir:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            self.csv_file = (self.output_dir / "adaptive_odometry.csv").open("w", newline="")
            self.writer = csv.writer(self.csv_file)
            self.writer.writerow([
                "stamp_ns", "x", "y", "yaw", "status", "prior", "inliers", "overlap", "rmse_m",
                "reference_stamp_ns", "reference_yaw",
                "iterations", "compute_ms", "wall_queue_ms", "replay_lag_ms",
                *(f"lambda_{i}" for i in range(3)), *(f"observability_{i}" for i in range(3)),
                *(f"q_{axis}{i}" for axis in ("x", "y", "scaled_yaw") for i in range(3)),
                *(f"cov_{a}{b}" for a in ("x", "y", "yaw") for b in ("x", "y", "yaw")),
            ])

        self.tf_buffer = Buffer()
        self.listener = TransformListener(self.tf_buffer, self)
        self.tf = TransformBroadcaster(self) if self.settings["publish_tf"] else None
        self.pub_odom = self.create_publisher(Odometry, "/odometry/adaptive", 20)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/odometry/adaptive/diagnostics", 10)
        self.pub_scan = None
        if self.settings["publish_slam_scan"]:
            self.pub_scan = self.create_publisher(LaserScan, self.settings["slam_scan_topic"], 20)
        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT) if self.online else 40
        self.create_subscription(LaserScan, self.settings["scan_topic"], self.on_scan, scan_qos)
        self.create_subscription(Odometry, self.settings["prior_topic"], self.on_prior, 60)
        self.create_subscription(Odometry, "/wheel/odom", self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, "/dynamuhsim/imu/data_raw", self.on_imu, qos_profile_sensor_data)
        if self.mode == "d2":
            self.create_subscription(Odometry, "/visual/odom_validated", self.on_vo, 40)
            self.create_subscription(DiagnosticArray, "/visual/replay_frame_status", self.on_vo_status, 60)
        self.create_timer(0.004 if self.online else 0.02, self.drain,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Adaptive odometry ready ({self.mode}, scan={self.settings['scan_topic']})")

    def ns(self, name: str) -> int:
        return int(self.settings[name] * 1e9)

    def on_wheel(self, msg: Odometry) -> None:
        if np.isfinite(twist_vector(msg)).all() and stamp_ns(msg.header.stamp) > 0:
            self.wheel.put(stamp_ns(msg.header.stamp), True)

    def on_imu(self, msg: Imu) -> None:
        if math.isfinite(msg.angular_velocity.z) and stamp_ns(msg.header.stamp) > 0:
            self.imu.put(stamp_ns(msg.header.stamp), True)

    def on_prior(self, msg: Odometry) -> None:
        if msg.child_frame_id != self.base_frame or msg.header.frame_id != self.prior_frame:
            return
        try:
            cov = planar_covariance(msg.twist.covariance)
        except ValueError:
            return
        twist = twist_vector(msg)
        stamp = stamp_ns(msg.header.stamp)
        if stamp > 0 and np.isfinite(twist).all():
            self.prior.put(stamp, MotionSample(twist, cov))

    def on_vo(self, msg: Odometry) -> None:
        try:
            cov = planar_covariance(msg.twist.covariance)
            transform = self.extrinsic(msg.child_frame_id, msg.header.stamp)
        except (ValueError, TransformException):
            return
        # Planar velocity at the base origin, including the offset to the VO child.
        # The existing gate validates planar twist in base_link.
        offset = transform[:2, 3]
        jac = np.column_stack((transform[:2, :2], (offset[1], -offset[0])))
        twist = jac @ twist_vector(msg)
        if np.isfinite(twist).all():
            self.vo.put(stamp_ns(msg.header.stamp), (twist, jac @ cov @ jac.T))

    def on_vo_status(self, msg: DiagnosticArray) -> None:
        if msg.status and stamp_ns(msg.header.stamp) > 0:
            self.vo_status.put(stamp_ns(msg.header.stamp), msg.status[0].level == DiagnosticStatus.OK)

    def on_scan(self, msg: LaserScan) -> None:
        stamp = stamp_ns(msg.header.stamp)
        self.counts["received"] += 1
        if (stamp <= self.last_stamp or stamp in self.scans.stamps
                or (self.online and stamp <= self.latest_scan_stamp)):
            self.counts["invalid_stamp"] += 1
            return
        if len(self.scans.stamps) == self.scans.limit:
            self.counts["queue_dropped"] += 1
        self.latest_scan_stamp = max(self.latest_scan_stamp, stamp)
        self.scans.put(stamp, (time.monotonic_ns(), msg))

    def extrinsic(self, source: str, stamp) -> np.ndarray:
        if source not in self.extrinsics:
            tr = self.tf_buffer.lookup_transform(self.base_frame, source, Time.from_msg(stamp)).transform
            q = tr.rotation
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_quat((q.x, q.y, q.z, q.w)).as_matrix()
            transform[:3, 3] = (tr.translation.x, tr.translation.y, tr.translation.z)
            self.extrinsics[source] = transform
        return self.extrinsics[source]

    def motion_sample(self, stamp: int) -> MotionSample | None:
        sample = odom_at(self.prior, stamp, self.ns("prior_gap_s"))
        if sample is None and self.online:
            previous, sample = self.prior.last_before(stamp)
            if previous is None or stamp - previous > self.ns("online_prior_hold_s"):
                return None
        return sample

    def report_dropped_scan(self, msg: LaserScan, reason: str, age_ns: int) -> None:
        status = DiagnosticStatus(
            name="adaptive_odometry", level=DiagnosticStatus.WARN, message=reason,
            values=[KeyValue(key="scan_to_output_ms", value=f"{age_ns / 1e6:.3f}")],
        )
        self.pub_diag.publish(DiagnosticArray(header=msg.header, status=[status]))

    def motion(self, start: int, end: int) -> tuple[np.ndarray, np.ndarray, str]:
        dt = (end - start) / 1e9
        middle = (start + end) // 2
        sample = self.motion_sample(middle)
        velocity = np.zeros(3)
        # Velocity uncertainty for unavailable components, plus independent process noise below.
        cov = np.diag((0.60**2, 0.60**2, 0.85**2))
        wheel = sample is not None and self.wheel.fresh(middle, self.ns("wheel_age_s"))
        imu = sample is not None and self.imu.fresh(middle, self.ns("imu_age_s"))
        if wheel:
            velocity[:] = sample.twist
            cov[:] = sample.twist_cov + np.diag((0.08**2, 0.15**2, 0.10**2))
        elif imu:
            velocity[2] = sample.twist[2]
            cov[2, 2] = sample.twist_cov[2, 2] + 0.10**2

        vo_stamp, vo = self.vo.last_before(middle)
        gate_stamp, gate_ok = self.vo_status.last_before(middle)
        use_vo = (vo is not None and middle - vo_stamp <= self.ns("vo_age_s")
                  and (gate_stamp is None or gate_ok or gate_stamp < vo_stamp))
        if use_vo:
            vo_velocity, vo_cov = vo
            # Scale the VO covariance as a whole so cross-terms stay consistent.
            vo_cov = 2 * vo_cov + np.diag((0.04**2, 0.06**2))
            if wheel:
                observation = np.eye(3)[:2]
                gain = np.linalg.solve(cov[:2, :2] + vo_cov, cov[:2, :]).T
                # VO contributes x/y only, while wheel/IMU supplies the yaw rate.
                gain[2] = 0
                velocity += gain @ (vo_velocity - velocity[:2])
                remaining = np.eye(3) - gain @ observation
                cov = remaining @ cov @ remaining.T + gain @ vo_cov @ gain.T
            else:
                velocity[:2], cov[:2, :2] = vo_velocity, vo_cov
        source = ("vo_prior" if use_vo else "wheel_imu_prior" if wheel and imu
                  else "partial_prior" if wheel or imu else "no_prior")

        if dt > 0.30:
            # An endpoint velocity does not observe the full missing interval.
            return np.zeros(3), np.diag((0.60**2, 0.60**2, 0.85**2)) * dt, "no_prior"
        angle = velocity[2] * dt
        sinc = np.sinc(angle / (2 * np.pi))
        delta = np.r_[rotation(angle / 2) @ velocity[:2] * dt * sinc, wrap(angle)]
        increment_cov = cov * dt**2 + np.diag((0.035**2, 0.055**2, 0.040**2)) * dt
        return delta, increment_cov, source

    def drain(self) -> None:
        while self.scans.stamps:
            stamp = self.scans.stamps[0]
            arrival, msg = self.scans.values[0]
            now = time.monotonic_ns()
            if self.online:
                age = self.get_clock().now().nanoseconds - stamp
                if age > self.ns("max_scan_age_s") or age < -50_000_000:
                    self.scans.pop(0)
                    self.counts["stale_scan"] += 1
                    self.report_dropped_scan(msg, "scan_stamp_invalid", age)
                    continue
                midpoint = (stamp + self.last_stamp) // 2
                if (self.last_stamp and self.prior.stamps
                        and 0 < midpoint - self.prior.stamps[-1] <= (
                            self.ns("online_prior_hold_s") + self.ns("online_wait_s")
                        )
                        and self.motion_sample(midpoint) is None and now - arrival < self.ns("online_wait_s")):
                    break
            elif not ready(stamp, arrival, self.latest_scan_stamp, now,
                           self.ns("scan_wait_s"), self.ns("max_scan_wait_wall_s")):
                break
            try:
                laser = self.extrinsic(msg.header.frame_id, msg.header.stamp)
            except (ValueError, TransformException):
                timeout = "online_wait_s" if self.online else "max_scan_wait_wall_s"
                if now - arrival < self.ns(timeout):
                    break
                self.counts["tf_missing"] += 1
                self.scans.pop(0)
                if self.online:
                    self.report_dropped_scan(msg, "missing_lidar_tf", self.get_clock().now().nanoseconds - stamp)
                continue
            self.scans.pop(0)
            self.process(msg, stamp, arrival, laser)

    def use_keyframe(self, reference: ReferenceScan, stamp: int) -> None:
        self.reference = reference
        self.reference_stamp = stamp
        self.reference_pose = self.pose.copy()
        self.reference_cov = self.cov.copy()
        self.prediction = np.zeros(3)
        self.prediction_cov = np.zeros((3, 3))
        self.failures = 0
        self.counts["keyframes"] += 1

    def process(self, msg: LaserScan, stamp: int, arrival: int, laser: np.ndarray) -> None:
        t0 = time.monotonic_ns()
        max_range = self.settings["scan_max_range_m"]
        beams = scan_points(
            np.asarray(msg.ranges), msg.angle_min, msg.angle_increment,
            max(msg.range_min, self.settings["scan_min_range_m"]),
            min(msg.range_max, max_range) if max_range > 0 else msg.range_max, laser,
        )
        previous_pose = self.pose.copy()
        dt = (stamp - self.last_stamp) / 1e9 if self.last_stamp else 0.0
        source = "initial"
        status = "initial"
        match = None
        twist_cov = np.diag((0.6**2, 0.6**2, 0.85**2))
        if self.last_stamp:
            delta, inc_cov, source = self.motion(self.last_stamp, stamp)
            self.counts[source] += 1
            self.prediction_cov = compose_covariance(self.prediction, delta, self.prediction_cov, inc_cov)
            self.prediction = compose(self.prediction, delta)
            seed = compose(self.pose, delta)
            if self.online and dt > 0.30:
                self.reference = None
            if self.reference is not None:
                match = match_scan(
                    beams, self.reference, between(self.reference_pose, seed), self.prediction,
                    self.prediction_cov, self.config, directional=self.mode != "d0",
                )
            status = match.status if match else "no_reference"
            if status == "matched":
                self.cov = compose_covariance(self.reference_pose, match.pose, self.reference_cov, match.covariance)
                self.pose = compose(self.reference_pose, match.pose)
                self.failures = 0
                self.counts["matched"] += 1
                # The past and present estimates share the same keyframe. Sum relative
                # uncertainty as a conservative bound instead of differencing global marginals.
                twist_cov = (2 * match.covariance + inc_cov) / max(dt**2, 1e-6)
            else:
                self.cov = compose_covariance(self.pose, delta, self.cov, inc_cov)
                self.pose = seed
                self.counts["fallback"] += 1
                self.failures += 1
                twist_cov = inc_cov / max(dt**2, 1e-6)
        self.last_stamp = stamp

        used_reference_stamp, used_reference_yaw = self.reference_stamp, self.reference_pose[2]
        replace = self.reference is None or self.failures >= self.settings["reset_after_failures"]
        if status == "matched":
            relative = match.pose
            replace = (np.linalg.norm(relative[:2]) >= self.settings["keyframe_distance_m"]
                       or abs(relative[2]) >= self.settings["keyframe_yaw_rad"]
                       or stamp - self.reference_stamp >= self.ns("keyframe_age_s")
                       or match.overlap < self.settings["keyframe_min_overlap"])
        if replace:
            reference = ReferenceScan(beams, self.config)
            if reference.count >= self.config.min_inliers:
                self.use_keyframe(reference, stamp)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = map(float, self.pose[:2])
        q = odom.pose.pose.orientation
        q.z, q.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        odom.pose.covariance = ros_covariance(self.cov)
        if dt:
            vx, vy, wz = between(previous_pose, self.pose) / dt
            odom.twist.twist.linear.x, odom.twist.twist.linear.y = float(vx), float(vy)
            odom.twist.twist.angular.z = float(wz)
        odom.twist.covariance = ros_covariance(twist_cov)

        if self.tf:
            tf = TransformStamped()
            tf.header, tf.child_frame_id = odom.header, self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = map(float, self.pose[:2])
            tf.transform.rotation = q
            self.tf.sendTransform(tf)
        self.pub_odom.publish(odom)
        if self.pub_scan:
            self.pub_scan.publish(msg)
        self.counts["published"] += 1
        self.record(odom, match, status, source, t0, arrival, used_reference_stamp, used_reference_yaw)

    def record(self, odom, match, status: str, source: str, t0: int, arrival: int,
               reference_stamp: int, reference_yaw: float) -> None:
        compute_ms = (time.monotonic_ns() - t0) / 1e6
        lag_ms = (self.get_clock().now().nanoseconds - self.last_stamp) / 1e6
        eigenvalues = match.eigenvalues if match else np.zeros(3)
        observable = match.observability if match else np.zeros(3)
        vectors = match.eigenvectors if match else np.eye(3)
        if self.csv_file:
            self.writer.writerow([
                self.last_stamp, *self.pose, status, source, match.inliers if match else 0,
                match.overlap if match else 0, match.rmse_m if match else math.nan,
                reference_stamp, reference_yaw, match.iterations if match else 0, compute_ms, (t0 - arrival) / 1e6, lag_ms,
                *eigenvalues, *observable, *vectors.ravel(), *self.cov.ravel(),
            ])
        state = DiagnosticStatus()
        state.name = "adaptive_odometry"
        state.level = DiagnosticStatus.OK if status in ("initial", "matched") else DiagnosticStatus.WARN
        state.message = status
        state.values = [
            KeyValue(key="prior", value=source),
            KeyValue(key="reference_stamp_ns", value=str(reference_stamp)),
            KeyValue(key="eigenvalues", value=json.dumps(eigenvalues.tolist())),
            KeyValue(key="eigenvectors_scaled", value=json.dumps(vectors.tolist())),
            KeyValue(key="observability", value=json.dumps(observable.tolist())),
            KeyValue(key="inliers", value=str(match.inliers if match else 0)),
            KeyValue(key="overlap", value=str(match.overlap if match else 0)),
            KeyValue(key="rmse_m", value=str(match.rmse_m if match else math.nan)),
            KeyValue(key="compute_ms", value=f"{compute_ms:.3f}"),
            KeyValue(key="scan_to_output_ms", value=f"{lag_ms:.3f}"),
            KeyValue(key="queue_ms", value=f"{(t0 - arrival) / 1e6:.3f}"),
            KeyValue(key="queue_dropped", value=str(self.counts["queue_dropped"])),
            KeyValue(key="stale_scans", value=str(self.counts["stale_scan"])),
        ]
        self.pub_diag.publish(DiagnosticArray(header=odom.header, status=[state]))

    def close(self) -> None:
        if self.csv_file:
            self.csv_file.close()
            (self.output_dir / "adaptive_stats.json").write_text(json.dumps(self.counts, indent=2) + "\n")


def main() -> None:
    rclpy.init()
    node = AdaptiveOdometry()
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
