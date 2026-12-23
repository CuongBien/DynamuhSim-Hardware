#!/usr/bin/python3
"""Read-only diagnostics during a crossing in front of the stationary robot."""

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
    parser.add_argument("--source", choices=("yolo_rgbd", "depth"), default="yolo_rgbd")
    parser.add_argument("--seconds", type=int, default=20)
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error("Duration must be positive")
    topic = "/shadow/grid" if args.mode == "shadow" else "/social/grid"
    rclpy.init(args=[])
    node = rclpy.create_node("social_read_only_check")
    ages, compute, moving, rss, heights = [], [], [], [], []
    arrivals = []
    detector_ms, rgbd_ms, rgbd_arrivals = [], [], []
    people = Counter()
    ids = Counter()
    backends = Counter()
    profiles = Counter()
    grid_steps = Counter()
    grids_by_backend = Counter()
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
            or msg.step_ns not in (100_000_000, 400_000_000)
            or len(msg.data) != 13 * 120 * 120
            or not 0 <= age <= 250
        ):
            invalid += 1
            return
        arrivals.append(time.monotonic())
        grid_steps[msg.step_ns] += 1
        ages.append(age)
        nonempty += int(any(msg.data))

    def status(msg):
        state = json.loads(msg.data)
        if (state.get("source") != args.source or state.get("mode") != args.mode
                or state.get("model") != "stgcnn"):
            return
        backends.update([state.get("backend", "unknown")])
        profiles.update([state.get("social_profile", "unknown")])
        grids_by_backend.update([state.get("raster_backend", "unknown")])
        ids.update(row["id"] for row in state["tracks"] if not row["held"])
        moving.append(any(not row["held"] for row in state["tracks"]))
        compute.append(state["compute_ms"])
        if args.source == "depth":
            heights.append(state["sensors"]["depth"]["height_m"])
        rss.append(state["peak_rss_mib"])

    if args.source == "yolo_rgbd":
        from dynamuhsim_perception_msgs.msg import HumanDetectionArray

        def detections(msg):
            rgbd_arrivals.append(time.monotonic())
            people["frames"] += 1
            people["boxes"] += len(msg.detections)
            people["poses_odom"] += sum(d.has_odom_pose for d in msg.detections)
            detector_ms.append(msg.inference_time_ms)
            rgbd_ms.append(msg.processing_time_ms)

        node.create_subscription(HumanDetectionArray, "/perception/human_detections", detections, 2)
        inputs = ["/camera/camera/color/image_raw", "/camera/camera/color/camera_info",
                  "/camera/camera/aligned_depth_to_color/image_raw", "/perception/human_detections"]
    else:
        inputs = ["/camera/camera/depth/image_rect_raw", "/camera/camera/depth/camera_info"]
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
        stopped = time.monotonic()
        controller = any(
            s.node_name == "controller_server"
            for s in node.get_subscriptions_info_by_topic(topic)
        )
        publishers = {
            key: node.count_publishers(key)
            for key in [*inputs, "/social/tracks", topic]
        }
        # A fresh sample at arrival can still expire before its successor.
        gaps = [1000 * (b - a) for a, b in pairwise(arrivals)]
        rgbd_gaps = [1000 * (b - a) for a, b in pairwise(rgbd_arrivals)]
        expired = sum(age + gap > 250.0 for age, gap in zip(ages, gaps))
        if arrivals and ages[-1] + (stopped - arrivals[-1]) * 1000 > 250.0:
            expired += 1
        ok = (
            all(count == 1 for count in publishers.values())
            and (args.source == "depth" or people["poses_odom"] > 0)
            and any(moving)
            and nonempty > 0
            and not invalid
            and controller == (args.mode == "mppi")
        )
        print(
            json.dumps(
                {
                    "mode": args.mode,
                    "source": args.source,
                    "social_profiles": dict(profiles),
                    "grid_steps_ns": dict(grid_steps),
                    "publishers": publishers,
                    "people": dict(people),
                    "yolo_p95_ms": p95(detector_ms),
                    "rgbd_with_tf_p95_ms": p95(rgbd_ms),
                    "controller_subscribed": controller,
                    "valid_grids": len(ages),
                    "stale_or_invalid": invalid,
                    "nonempty": nonempty,
                    "moving_forecasts": sum(moving),
                    "moving_frames_by_id": dict(ids),
                    "inference_backends": dict(backends),
                    "grid_backends": dict(grids_by_backend),
                    "max_between_rgbd_ms": round(max(rgbd_gaps), 2) if rgbd_gaps else None,
                    "max_between_grids_ms": round(max(gaps), 2) if gaps else None,
                    "grid_expirations": expired,
                    "status_frames": len(moving),
                    "age_p95_ms": p95(ages),
                    "compute_p95_ms": p95(compute),
                    "camera_height_tf_m": heights[-1] if heights else None,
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
