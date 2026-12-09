#!/usr/bin/env python3
"""Pair recorded RGB and aligned depth by capture timestamp before RTAB-Map."""
from __future__ import annotations

from collections import Counter
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rtabmap_msgs.msg import RGBDImage
from sensor_msgs.msg import CameraInfo, Image

from dynamuhsim_odometry.adaptive_timing import Timeline, ready, stamp_ns


class OfflineRgbdSync(Node):
    def __init__(self) -> None:
        super().__init__("offline_rgbd_sync")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("max_pair_skew_s", 0.033)
        self.declare_parameter("reorder_s", 0.09)
        self.declare_parameter("min_pair_interval_s", 0.115)
        self.declare_parameter("max_wall_wait_s", 0.9)
        self.declare_parameter("calibration_age_s", 3.0)
        self.rgb = Timeline(40)
        self.depth = Timeline(60)
        self.info = Timeline(100)
        self.counts = Counter()
        self.pair_skew_ms: list[float] = []
        self.release_age_ms: list[float] = []
        self.last_rgb = 0
        self.last_output = 0
        sensor_qos = QoSProfile(depth=24)
        self.pub = self.create_publisher(RGBDImage, "/visual/replay_rgbd", 12)
        self.create_subscription(Image, "/camera/camera/color/image_raw",
                                 lambda msg: self.receive(self.rgb, msg, "rgb"), sensor_qos)
        self.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw",
                                 lambda msg: self.receive(self.depth, msg, "depth"), sensor_qos)
        self.create_subscription(CameraInfo, "/camera/camera/color/camera_info",
                                 lambda msg: self.receive(self.info, msg, "camera_info"), sensor_qos)
        self.create_timer(0.01, self.drain, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def ns(self, name: str) -> int:
        return int(self.get_parameter(name).value * 1e9)

    def receive(self, stream: Timeline, msg, name: str) -> None:
        stamp = stamp_ns(msg.header.stamp)
        self.counts[name] += 1
        if stamp <= 0 or (name == "rgb" and stamp <= self.last_rgb):
            self.counts[f"{name}_late_or_invalid"] += 1
            return
        if len(stream.stamps) == stream.limit and name == "rgb":
            self.counts["rgb_queue_full"] += 1
        if not stream.put(stamp, (time.monotonic_ns(), msg)):
            self.counts[f"{name}_duplicate"] += 1

    def calibration(self, stamp: int, image: Image) -> CameraInfo | None:
        for i in range(len(self.info.values) - 1, -1, -1):
            when = self.info.stamps[i]
            if when > stamp:
                continue
            if stamp - when > self.ns("calibration_age_s"):
                break
            _, info = self.info.values[i]
            if (info.header.frame_id == image.header.frame_id and info.k[0] > 0
                    and (info.width, info.height) == (image.width, image.height)):
                return info
        return None

    def drain(self) -> None:
        while self.rgb.stamps:
            stamp = self.rgb.stamps[0]
            arrival, image = self.rgb.values[0]
            watermark = self.depth.stamps[-1] if self.depth.stamps else 0
            if not ready(stamp, arrival, watermark, time.monotonic_ns(),
                         self.ns("reorder_s"), self.ns("max_wall_wait_s")):
                break
            nearest = self.depth.nearest_index(stamp)
            calibration = self.calibration(stamp, image)
            if not calibration and time.monotonic_ns() - arrival < self.ns("max_wall_wait_s"):
                break
            self.rgb.pop(0)
            self.last_rgb = stamp
            if nearest is None or abs(self.depth.stamps[nearest] - stamp) > self.ns("max_pair_skew_s"):
                self.counts["rejected_no_depth"] += 1
                continue
            if not calibration:
                self.counts["rejected_no_calibration"] += 1
                continue
            depth_stamp, (_, depth) = self.depth.pop(nearest)
            if ((image.width, image.height) != (depth.width, depth.height)
                    or image.header.frame_id != depth.header.frame_id):
                self.counts["rejected_alignment"] += 1
                continue
            pair_stamp = max(stamp, depth_stamp)
            if pair_stamp <= self.last_output:
                self.counts["rejected_order"] += 1
                continue
            if self.last_output and pair_stamp - self.last_output < self.ns("min_pair_interval_s"):
                self.counts["skipped_rate_limit"] += 1
                continue
            out = RGBDImage()
            out.header.frame_id = image.header.frame_id
            out.header.stamp = image.header.stamp if stamp >= depth_stamp else depth.header.stamp
            out.rgb = image
            out.depth = depth
            out.rgb_camera_info = calibration
            out.depth_camera_info = calibration
            self.pub.publish(out)
            self.last_output = pair_stamp
            self.counts["paired"] += 1
            self.pair_skew_ms.append(abs(stamp - depth_stamp) / 1e6)
            self.release_age_ms.append((self.get_clock().now().nanoseconds - pair_stamp) / 1e6)

    def close(self) -> None:
        output_dir = self.get_parameter("output_dir").value
        if output_dir:
            data = dict(self.counts)
            for name, values in (("pair_skew_ms", self.pair_skew_ms), ("release_age_ms", self.release_age_ms)):
                data[name] = dict(zip(("p50", "p95", "max"), np.percentile(values, (50, 95, 100)).tolist())) if values else None
            path = Path(output_dir)
            path.mkdir(parents=True, exist_ok=True)
            (path / "rgbd_sync_stats.json").write_text(json.dumps(data, indent=2) + "\n")


def main() -> None:
    rclpy.init()
    node = OfflineRgbdSync()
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
