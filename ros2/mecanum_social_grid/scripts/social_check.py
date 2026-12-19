#!/usr/bin/python3
"""Read-only diagnostics for LiDAR + depth fusion while a person crosses in front of the stationary robot."""

import argparse
import json
import math
import time
from collections import Counter
from itertools import pairwise

import rclpy
from mecanum_social_grid.msg import TimedGrid
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String


def p95(values):
    return (
        round(sorted(values)[math.ceil(0.95 * len(values)) - 1], 2) if values else None
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("shadow", "mppi"), default="shadow")
    parser.add_argument("--seconds", type=int, default=20)
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error("Duration must be positive")
    topic = "/shadow/grid" if args.mode == "shadow" else "/social/grid"
    rclpy.init(args=[])
    node = rclpy.create_node("social_read_only_check")
    ages, compute, moving, rss = [], [], [], []
    camera, laser, skews = [], [], []
    matched = candidates = 0
    lidar_seen = depth_seen = 0
    degraded = {}
    arrivals = []
    ids = Counter()
    nonempty = 0
    invalid = 0

    def grid(msg):
        nonlocal nonempty, invalid
        if msg.header.stamp.sec < 0 or msg.header.stamp.nanosec >= 1_000_000_000:
            invalid += 1
            return
        age = (
            node.get_clock().now().nanoseconds
            - Time.from_msg(msg.header.stamp).nanoseconds
        ) * 1e-6
        if (
            msg.header.frame_id != "odom"
            or msg.width != 120
            or msg.height != 120
            or len(msg.data) != 13 * 120 * 120
            or not 0 <= age <= 250
        ):
            invalid += 1
            return
        arrivals.append(time.monotonic())
        ages.append(age)
        nonempty += int(any(msg.data))

    def status(msg):
        nonlocal matched, candidates, lidar_seen, depth_seen, degraded
        state = json.loads(msg.data)
        if state.get("source") != "fusion" or state.get("model") != "stgcnn":
            return
        ids.update(row["id"] for row in state["tracks"] if not row["held"])
        moving.append(any(not row["held"] for row in state["tracks"]))
        compute.append(state["compute_ms"])
        sensors = state["sensors"]
        if sensors["depth"]["height_m"] is not None:
            camera.append(sensors["depth"]["height_m"])
        laser.append(sensors["lidar"]["height_m"])
        if state["skew_s"] is not None:  # None: LiDAR-only frame, no depth partner
            skews.append(1000 * state["skew_s"])
        matched += state["matched"]
        candidates += state["detections"]
        lidar_seen += int(sensors["lidar"]["candidates"] > 0)
        depth_seen += int(sensors["depth"]["candidates"] > 0)
        degraded = state["degraded"]
        rss.append(state["peak_rss_mib"])

    node.create_subscription(TimedGrid, topic, grid, qos_profile_sensor_data)
    node.create_subscription(String, "/social/tracks", status, 2)
    try:
        print(
            f"Listening to {topic} for {args.seconds}s. Keep robot stationary and walk across its view.",
            flush=True,
        )
        until = time.monotonic() + args.seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        controller = any(
            s.node_name == "controller_server"
            for s in node.get_subscriptions_info_by_topic(topic)
        )
        publishers = {
            key: node.count_publishers(key)
            for key in [
                "/scan",
                "/camera/camera/depth/image_rect_raw",
                "/camera/camera/depth/camera_info",
                "/social/tracks",
                topic,
            ]
        }
        stopped = time.monotonic()
        # A fresh sample at arrival can still expire before its successor.
        gaps = [1000 * (b - a) for a, b in pairwise(arrivals)]
        expired = sum(age + gap > 250.0 for age, gap in zip(ages, gaps))
        if arrivals and ages[-1] + (stopped - arrivals[-1]) * 1000 > 250.0:
            expired += 1
        ok = (
            all(count == 1 for count in publishers.values())
            and any(moving)
            and nonempty > 0
            and not invalid
            and controller == (args.mode == "mppi")
        )
        print(
            json.dumps(
                {
                    "mode": args.mode,
                    "publishers": publishers,
                    "controller_subscribed": controller,
                    "valid_grids": len(ages),
                    "stale_or_invalid": invalid,
                    "nonempty": nonempty,
                    "moving_forecasts": sum(moving),
                    "moving_frames_by_id": dict(ids),
                    "max_between_grids_ms": round(max(gaps), 2) if gaps else None,
                    "grid_expirations": expired,
                    "status_frames": len(moving),
                    "age_p95_ms": p95(ages),
                    "compute_p95_ms": p95(compute),
                    "skew_p95_ms": p95(skews),
                    "frames_with_lidar_candidates": lidar_seen,
                    "frames_with_depth_candidates": depth_seen,
                    "fused_candidates": candidates,
                    "matched_lidar_depth": matched,
                    "degraded_frames": degraded,
                    "camera_height_tf_m": round(camera[-1], 3) if camera else None,
                    "lidar_height_tf_m": round(laser[-1], 3) if laser else None,
                    "peak_rss_mib": max(rss, default=None),
                    "observed": ok,
                    "continuous_after_first_grid": bool(ages)
                    and not expired
                    and not invalid,
                },
                indent=2,
            )
        )
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
