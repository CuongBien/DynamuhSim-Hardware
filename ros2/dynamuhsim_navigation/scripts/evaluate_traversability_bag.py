#!/usr/bin/env python3
"""Replay timestamped depth samples into the E08.2 ground grid without starting the robot."""
from __future__ import annotations

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage
import yaml

DEPTH = "/camera/camera/depth/image_rect_raw"
CALIBRATION = "/camera/camera/depth/camera_info"
TF_STATIC = "/tf_static"
LOCAL = "/traversability/local_grid"
EDGE = "/traversability/edge_evidence"


def stamp_ns(header) -> int:
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def open_reader(bag: Path, storage: str, topics: list[str]):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return reader


def spin_until(node, condition, seconds: float) -> bool:
    deadline = time.monotonic() + seconds
    while not condition() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.015)
    return condition()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=30)
    parser.add_argument("--domain", type=int, default=97)
    args = parser.parse_args()
    if args.samples < 2:
        parser.error("--samples must be at least 2")
    if not 1 <= args.domain <= 232:
        parser.error("--domain must be a separate nonzero ROS domain")
    metadata = yaml.safe_load((args.bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    begin = metadata["starting_time"]["nanoseconds_since_epoch"]
    duration = metadata["duration"]["nanoseconds"]
    storage = metadata["storage_identifier"]
    available = {v["topic_metadata"]["name"] for v in metadata["topics_with_message_count"]}
    if missing := {DEPTH, CALIBRATION, TF_STATIC} - available:
        parser.error("bag lacks required topics " + ", ".join(sorted(missing)))

    # Read the recorded fixed camera extrinsics independently of image sampling.
    transforms = {}
    static_reader = open_reader(args.bag, storage, [TF_STATIC])
    while static_reader.has_next():
        _, serialized, _ = static_reader.read_next()
        for transform in deserialize_message(serialized, TFMessage).transforms:
            transforms[transform.child_frame_id] = transform
    args.out.parent.mkdir(parents=True, exist_ok=True)

    # Give every input and output a private topic, including TF and the original
    # E08.2 cloud outputs. Domain isolation is independent of topic isolation.
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    rclpy.init(domain_id=args.domain)
    node = rclpy.create_node("traversability_bag_evaluator")
    prefix = f"/e086e_eval_{os.getpid()}"
    remaps = {topic: prefix + topic for topic in (
        DEPTH, CALIBRATION, TF_STATIC, "/tf", LOCAL, EDGE,
        "/camera/obstacles_cloud", "/camera/clearing_cloud", "/diagnostics",
    )}
    depth_pub = node.create_publisher(Image, remaps[DEPTH], 2)
    info_pub = node.create_publisher(CameraInfo, remaps[CALIBRATION], 2)
    tf_pub = node.create_publisher(
        TFMessage, remaps[TF_STATIC], QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    replies: dict[tuple[str, int], OccupancyGrid] = {}
    node.create_subscription(
        OccupancyGrid, remaps[LOCAL], lambda m: replies.__setitem__((LOCAL, stamp_ns(m.header)), m), 5,
    )
    node.create_subscription(
        OccupancyGrid, remaps[EDGE], lambda m: replies.__setitem__((EDGE, stamp_ns(m.header)), m), 5,
    )
    config = str(Path(get_package_share_directory("dynamuhsim_navigation")) / "config/rgbd_obstacle_cloud.yaml")
    with args.out.with_suffix(".log").open("w") as log:
        proc = subprocess.Popen([
            "ros2", "run", "dynamuhsim_navigation", "rgbd_obstacle_cloud_node", "--ros-args",
            "--params-file", config, "-p", "enable_ground_grid:=true", "-p", "max_input_age_sec:=0.0",
            "-p", "max_rate_hz:=0.0", "-p", "temporal_consistency_enabled:=false",
            "-p", "camera_timeout_sec:=60.0",
            *(arg for original, private in remaps.items() for arg in ("-r", f"{original}:={private}")),
        ], env=dict(os.environ, ROS_DOMAIN_ID=str(args.domain)), stdout=log,
            stderr=subprocess.STDOUT, start_new_session=True)

    records = []
    discarded = Counter()
    retries = 0
    try:
        ready = spin_until(
            node, lambda: depth_pub.get_subscription_count() and info_pub.get_subscription_count()
            and node.count_publishers(remaps[LOCAL]) and node.count_publishers(remaps[EDGE]), 15.0,
        )
        if not ready:
            raise RuntimeError(f"Ground grid node unavailable; see {args.out.with_suffix('.log')}")
        tf_pub.publish(TFMessage(transforms=list(transforms.values())))
        spin_until(node, lambda: tf_pub.get_subscription_count() > 0, 2.0)

        reader = open_reader(args.bag, storage, [DEPTH, CALIBRATION])
        prime = True
        previous_stamp = 0
        # Avoid recorder startup and the tail, when one of the two streams may be absent.
        window_start = min(duration // 10, 2_000_000_000)
        targets = [begin + window_start + int(j * (duration - 2 * window_start) / (args.samples - 1))
                   for j in range(args.samples)]
        for target in targets:
            reader.seek(max(begin, target - 1_000_000_000))
            info = None
            failure = "image_or_calibration_unavailable"
            while reader.has_next():
                topic, data, received = reader.read_next()
                if received - target > 1_500_000_000:
                    break
                if topic == CALIBRATION:
                    info = deserialize_message(data, CameraInfo)
                elif received >= target and info is not None:
                    image = deserialize_message(data, Image)
                    stamp = stamp_ns(image.header)
                    if stamp <= previous_stamp or info.header.frame_id != image.header.frame_id:
                        continue
                    if (info.width, info.height) != (image.width, image.height):
                        continue
                    # Deliver calibration before depth and wait for the outputs for this exact stamp.
                    info_pub.publish(info)
                    if prime:
                        previous_stamp = stamp
                        depth_pub.publish(image)
                        spin_until(node, lambda: False, 0.25)
                        prime = False
                        continue
                    replies.clear()
                    depth_pub.publish(image)
                    previous_stamp = stamp
                    if not spin_until(node, lambda: (LOCAL, stamp) in replies and (EDGE, stamp) in replies, 0.8):
                        failure = "grid_unavailable"
                        retries += 1
                        continue
                    grid = replies[(LOCAL, stamp)]
                    edge = replies[(EDGE, stamp)]
                    labels = np.asarray(grid.data)
                    edges = np.flatnonzero(np.asarray(edge.data) == 100)
                    extent_x = grid.info.origin.position.x + (
                        edges % grid.info.width + 0.5) * grid.info.resolution
                    records.append({
                        "stamp_ns": stamp,
                        "traversable": int(np.count_nonzero(labels == 0)),
                        "non_traversable": int(np.count_nonzero(labels == 100)),
                        "unknown": int(np.count_nonzero(labels == -1)),
                        "edge_evidence": int(edges.size),
                        "edge_x_extent_m": extent_x[[extent_x.argmin(), extent_x.argmax()]].round(3).tolist()
                        if edges.size else None,
                    })
                    failure = ""
                    break
            if failure:
                discarded[failure] += 1
        report = {
            "bag": str(args.bag.resolve()), "requested_samples": args.samples,
            "processed_samples": len(records), "discarded": dict(discarded),
            "frames_retried": retries,
            "frames_with_floor": sum(row["traversable"] > 0 for row in records),
            "frames_with_edge_evidence": sum(row["edge_evidence"] > 0 for row in records),
            "totals": {key: sum(row[key] for row in records) for key in (
                "traversable", "non_traversable", "unknown", "edge_evidence")},
            "frames": records,
        }
        args.out.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps({key: value for key, value in report.items() if key != "frames"}), flush=True)
        return 0 if records else 1
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
