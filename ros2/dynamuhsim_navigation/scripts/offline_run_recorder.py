#!/usr/bin/env python3
"""Record offline SLAM trajectory (/pose + odom TF) and CPU/RAM/latency stats."""
from __future__ import annotations

import json
import math
import os
import subprocess
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from dynamuhsim_control.offline_slam_utils import (
    TRAJECTORY_CSV_HEADER,
    format_trajectory_row,
    quaternion_to_yaw,
)


def _sample_slam_process_usage() -> Optional[Tuple[float, float]]:
    """Return (cpu_pct, rss_mb) for any running slam_toolbox node process."""
    try:
        out = subprocess.check_output(
            ["ps", "-eo", "pcpu,rss,args"],
            text=True,
            timeout=1.0,
        )
    except (subprocess.SubprocessError, OSError):
        return None
    cpu_sum = 0.0
    rss_kb_sum = 0.0
    found = False
    for line in out.splitlines()[1:]:
        if "slam_toolbox_node" not in line:
            continue
        parts = line.split(None, 2)
        if len(parts) < 2:
            continue
        try:
            cpu_sum += float(parts[0])
            rss_kb_sum += float(parts[1])
            found = True
        except ValueError:
            continue
    if not found:
        return None
    return cpu_sum, rss_kb_sum / 1024.0


class OfflineRunRecorderNode(Node):
    """Persist trajectory CSV and SLAM runtime statistics for an offline replay."""

    def __init__(self) -> None:
        super().__init__("offline_run_recorder")
        self.declare_parameter("output_dir", "/tmp/offline_slam_run")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("allow_latest_odom_fallback", True)
        self._allow_latest_odom_fallback = self.get_parameter("allow_latest_odom_fallback").value

        self._output_dir = str(self.get_parameter("output_dir").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        scan_topic = str(self.get_parameter("scan_topic").value)

        os.makedirs(self._output_dir, exist_ok=True)
        self._traj_path = os.path.join(self._output_dir, "trajectory.csv")
        self._stats_path = os.path.join(self._output_dir, "runtime_stats.json")
        self._traj_file = open(self._traj_path, "w", encoding="utf-8")
        self._traj_file.write(TRAJECTORY_CSV_HEADER + "\n")
        self._traj_file.flush()

        self._tf_buffer = Buffer(cache_time=Duration(seconds=60.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._latest_odom: Tuple[float, float, float] = (math.nan, math.nan, math.nan)
        self._pose_count = 0
        self._scan_count = 0
        self._map_count = 0
        self._vo_raw_count = 0
        self._vo_val_count = 0
        self._traj_count = 0
        self._last_traj_sim_t: Optional[float] = None
        self._last_map_info: Dict[str, object] = {}
        self._pose_wall_gaps_ms: List[float] = []
        self._last_pose_wall_s: Optional[float] = None
        self._cpu_samples: List[float] = []
        self._rss_samples: List[float] = []
        self._start_wall_s = time.monotonic()

        be_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        rel_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            PoseWithCovarianceStamped, "/pose", self._on_pose, rel_qos
        )
        self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, be_qos)
        self.create_subscription(Odometry, "/visual/odom", self._on_vo_raw, rel_qos)
        self.create_subscription(Odometry, "/visual/odom_validated", self._on_vo_val, rel_qos)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, be_qos)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.create_timer(1.0, self._on_sample_timer)

        self.get_logger().info(
            f"Offline run recorder writing to {self._output_dir} (scan={scan_topic})"
        )

    def _on_vo_raw(self, _msg: Odometry) -> None:
        self._vo_raw_count += 1

    def _on_vo_val(self, _msg: Odometry) -> None:
        self._vo_val_count += 1

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._latest_odom = (
            float(p.x),
            float(p.y),
            quaternion_to_yaw(q.x, q.y, q.z, q.w),
        )

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan_count += 1
        stamp = msg.header.stamp
        sim_t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if self._last_traj_sim_t is not None and (sim_t - self._last_traj_sim_t) < 0.2:
            return
        try:
            tf_map = self._tf_buffer.lookup_transform(
                "map",
                self._base_frame,
                Time.from_msg(stamp),
                timeout=Duration(seconds=0.02),
            )
        except TransformException:
            return
        mt = tf_map.transform.translation
        mr = tf_map.transform.rotation
        map_yaw = quaternion_to_yaw(mr.x, mr.y, mr.z, mr.w)
        ox, oy, oyaw = self._lookup_odom_tf(stamp)
        self._traj_file.write(
            format_trajectory_row(sim_t, mt.x, mt.y, map_yaw, ox, oy, oyaw) + "\n"
        )
        self._last_traj_sim_t = sim_t
        self._traj_count += 1
        if self._traj_count % 25 == 0:
            self._traj_file.flush()

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map_count += 1
        self._last_map_info = {
            "width": int(msg.info.width),
            "height": int(msg.info.height),
            "resolution": float(msg.info.resolution),
            "origin_x": float(msg.info.origin.position.x),
            "origin_y": float(msg.info.origin.position.y),
        }

    def _lookup_odom_tf(self, stamp) -> Tuple[float, float, float]:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._odom_frame,
                self._base_frame,
                Time.from_msg(stamp),
                timeout=Duration(seconds=0.02),
            )
            tr = tf.transform.translation
            rot = tf.transform.rotation
            return (
                float(tr.x),
                float(tr.y),
                quaternion_to_yaw(rot.x, rot.y, rot.z, rot.w),
            )
        except TransformException:
            if self._allow_latest_odom_fallback:
                return self._latest_odom
            return math.nan, math.nan, math.nan

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        now_wall = time.monotonic()
        if self._last_pose_wall_s is not None:
            self._pose_wall_gaps_ms.append((now_wall - self._last_pose_wall_s) * 1000.0)
        self._last_pose_wall_s = now_wall

        stamp = msg.header.stamp
        sim_t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        self._pose_count += 1
        if self._last_traj_sim_t is not None and (sim_t - self._last_traj_sim_t) < 0.05:
            return
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        map_yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
        ox, oy, oyaw = self._lookup_odom_tf(stamp)
        self._traj_file.write(
            format_trajectory_row(sim_t, pos.x, pos.y, map_yaw, ox, oy, oyaw) + "\n"
        )
        self._last_traj_sim_t = sim_t
        self._traj_count += 1
        if self._traj_count % 25 == 0:
            self._traj_file.flush()

    def _on_sample_timer(self) -> None:
        usage = _sample_slam_process_usage()
        if usage is not None:
            self._cpu_samples.append(usage[0])
            self._rss_samples.append(usage[1])
        self.write_stats()

    def write_stats(self) -> None:
        """Flush trajectory file and persist runtime metrics JSON."""
        self._traj_file.flush()
        stats = {
            "wall_elapsed_s": round(time.monotonic() - self._start_wall_s, 3),
            "scan_msgs": self._scan_count,
            "pose_msgs": self._pose_count,
            "map_msgs": self._map_count,
            "vo_raw_msgs": self._vo_raw_count,
            "vo_validated_msgs": self._vo_val_count,
            "vo_accept_pct": round(
                100.0 * self._vo_val_count / self._vo_raw_count, 2
            )
            if self._vo_raw_count > 0
            else None,
            "map_info": self._last_map_info,
            "pose_update_interval_ms": {
                "count": len(self._pose_wall_gaps_ms),
                "mean": round(
                    sum(self._pose_wall_gaps_ms) / len(self._pose_wall_gaps_ms), 2
                )
                if self._pose_wall_gaps_ms
                else None,
                "max": round(max(self._pose_wall_gaps_ms), 2)
                if self._pose_wall_gaps_ms
                else None,
            },
            "slam_toolbox_cpu_pct": {
                "mean": round(sum(self._cpu_samples) / len(self._cpu_samples), 2)
                if self._cpu_samples
                else None,
                "max": round(max(self._cpu_samples), 2)
                if self._cpu_samples
                else None,
            },
            "slam_toolbox_rss_mb": {
                "mean": round(sum(self._rss_samples) / len(self._rss_samples), 2)
                if self._rss_samples
                else None,
                "max": round(max(self._rss_samples), 2)
                if self._rss_samples
                else None,
            },
        }
        tmp_path = self._stats_path + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as fh:
            json.dump(stats, fh, indent=2)
        os.replace(tmp_path, self._stats_path)

    def close(self) -> None:
        self.write_stats()
        self._traj_file.close()


def main() -> None:
    rclpy.init()
    node = OfflineRunRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
