#!/usr/bin/python3
"""Read-only diagnostics during a crossing in front of the stationary robot."""

import argparse
import json
import math
import sys
import time
from collections import Counter
from itertools import pairwise

import rclpy
from mecanum_social_grid.msg import TimedGrid
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String


# Oldest observation the forecaster still publishes, by source. A grid older than this on arrival is late.
ARRIVAL_MS = {"yolo_rgbd": 250.0, "depth": 250.0, "fused": 400.0}
# SocialGridCritic.max_age set by the launch files. MPPI falls back to its base critics beyond it.
CRITIC_AGE_MS = 600.0
# RGB-D and depth keep their stricter continuity target. Fused LiDAR at 10 Hz is judged by the critic's limit.
EXPIRY_MS = {**ARRIVAL_MS, "fused": CRITIC_AGE_MS}
COLOR = ["/camera/camera/color/image_raw", "/camera/camera/color/camera_info",
         "/camera/camera/aligned_depth_to_color/image_raw", "/perception/human_detections"]
INPUTS = {
    "yolo_rgbd": COLOR,
    "fused": [*COLOR, "/scan", "/perception/tracked_objects", "/perception/fused_objects"],
    "depth": ["/camera/camera/depth/image_rect_raw", "/camera/camera/depth/camera_info"],
}


def p95(values):
    return (
        round(sorted(values)[math.ceil(0.95 * len(values)) - 1], 2) if values else None
    )


def valid_grid(msg, age_ms, source):
    return (
        msg.header.frame_id == "odom"
        and msg.width == 120
        and msg.height == 120
        and msg.step_ns in (100_000_000, 200_000_000, 400_000_000)
        and len(msg.data) == 13 * 120 * 120
        and 0 <= age_ms <= ARRIVAL_MS[source]
    )


def expirations(ages, gaps, tail_ms, source):
    """Count grids that grew too old before their successor, or before the check ended."""
    waits = [*gaps, tail_ms] if ages else []
    return sum(age + wait > EXPIRY_MS[source] for age, wait in zip(ages, waits, strict=True))


def fused_people(msg):
    """Same selection as fused_points() in stgcnn_node.py."""
    return [o for o in msg.objects if o.tracking_state != 0 and o.class_id == 1 and o.semantic_confidence >= 0.25]


class SensorAges:
    """Time since each sensor last measured each fused person, taken from /perception/fused_objects."""

    def __init__(self):
        self.people = {}

    def add(self, people):
        for person in people:
            row = self.people.setdefault(str(person.id), {"lidar": [], "camera": []})
            for sensor, age in (("lidar", person.lidar_age_s), ("camera", person.camera_age_s)):
                # The fusion sends -1 until this sensor has measured the person.
                row[sensor].append(round(1000 * age, 1) if age >= 0 else None)

    def report(self):
        result = {}
        for key, row in self.people.items():
            result[key] = {"messages": len(row["lidar"])}
            for sensor in ("lidar", "camera"):
                known = [age for age in row[sensor] if age is not None]
                result[key][sensor] = {"never_measured": len(row[sensor]) - len(known),
                                       "last_ms": row[sensor][-1], "p95_ms": p95(known), "max_ms": max(known, default=None)}
        return result


class StatusSummary:
    """Figures collected from /social/tracks for one source and mode."""

    def __init__(self, source, mode):
        self.source, self.mode = source, mode
        self.sources, self.ids, self.backends, self.profiles = Counter(), Counter(), Counter(), Counter()
        self.grid_backends, self.forecasts, self.configurations = Counter(), Counter(), Counter()
        self.moving, self.compute, self.rss, self.heights = [], [], [], []
        self.publish_ages, self.measurement_ages = [], []

    def add(self, state):
        if state.get("mode") != self.mode or "model" not in state:
            return
        self.sources.update([state.get("source")])
        if state.get("source") != self.source:
            return
        self.backends.update([state.get("backend", "unknown")])
        self.profiles.update([state.get("social_profile", "unknown")])
        self.grid_backends.update([state.get("raster_backend", "unknown")])
        self.ids.update(row["id"] for row in state["tracks"] if not row["held"])
        self.moving.append(any(not row["held"] for row in state["tracks"]))
        self.forecasts.update(row.get("forecast_source", "unknown")
                              for row in [*state["tracks"], *state.get("warming_tracks", [])])
        self.compute.append(state["compute_ms"])
        self.rss.append(state["peak_rss_mib"])
        if "age_ms" in state:
            self.publish_ages.append(state["age_ms"])
        if self.source == "depth":
            self.heights.append(state["sensors"]["depth"]["height_m"])
        if self.source == "fused":
            self.measurement_ages += (state.get("measurement_age_ms") or {}).values()
            self.configurations.update(
                ["E0" if not state.get("fused_ids") else "E2" if state.get("warm_start") else "E1"])

    def report(self):
        return {
            "status_sources": dict(self.sources),
            "social_profiles": dict(self.profiles),
            "fused_configurations": dict(self.configurations),
            "status_frames": len(self.moving),
            "moving_forecasts": sum(self.moving),
            "moving_frames_by_id": dict(self.ids),
            "forecast_sources": dict(self.forecasts),
            "inference_backends": dict(self.backends),
            "grid_backends": dict(self.grid_backends),
            "publish_age_p95_ms": p95(self.publish_ages),
            "measurement_age_p95_ms": p95(self.measurement_ages),
            "compute_p95_ms": p95(self.compute),
            "camera_height_tf_m": self.heights[-1] if self.heights else None,
            "peak_rss_mib": max(self.rss, default=None),
        }


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("shadow", "mppi"), default="shadow")
    parser.add_argument("--source", choices=tuple(INPUTS), default="yolo_rgbd",
                        help="social_source of the running launch. start_web_nav.sh defaults to fused.")
    parser.add_argument("--seconds", type=int, default=20)
    args = parser.parse_args(argv)
    if args.seconds < 1:
        parser.error("Duration must be positive")
    return args


def main():
    args = arguments()
    topic = "/shadow/grid" if args.mode == "shadow" else "/social/grid"
    rclpy.init(args=[])
    node = rclpy.create_node("social_read_only_check")
    ages, arrivals = [], []
    detector_ms, rgbd_ms, rgbd_arrivals, fused_arrivals = [], [], [], []
    people = Counter()
    grid_steps = Counter()
    summary, sensor_ages = StatusSummary(args.source, args.mode), SensorAges()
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
        if not valid_grid(msg, age, args.source):
            invalid += 1
            return
        arrivals.append(time.monotonic())
        grid_steps[msg.step_ns] += 1
        ages.append(age)
        nonempty += int(any(msg.data))

    def status(msg):
        summary.add(json.loads(msg.data))

    if args.source in ("yolo_rgbd", "fused"):
        from dynamuhsim_perception_msgs.msg import HumanDetectionArray

        def detections(msg):
            rgbd_arrivals.append(time.monotonic())
            people["frames"] += 1
            people["boxes"] += len(msg.detections)
            people["poses_odom"] += sum(d.has_odom_pose for d in msg.detections)
            detector_ms.append(msg.inference_time_ms)
            rgbd_ms.append(msg.processing_time_ms)

        node.create_subscription(HumanDetectionArray, "/perception/human_detections", detections, 2)
    if args.source == "fused":
        from dynamuhsim_perception_msgs.msg import FusedObjectArray

        def fused(msg):
            fused_arrivals.append(time.monotonic())
            found = fused_people(msg)
            sensor_ages.add(found)
            people["fused_frames"] += 1
            people["fused_people"] += len(found)
            # A person counts for a sensor that measured them in this very message.
            people["measured_by_lidar"] += sum(o.lidar_age_s == 0 for o in found)
            people["measured_by_camera"] += sum(o.camera_age_s == 0 for o in found)

        node.create_subscription(FusedObjectArray, "/perception/fused_objects", fused, 2)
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
            for key in [*INPUTS[args.source], "/social/tracks", topic]
        }
        # A fresh sample at arrival can still expire before its successor.
        gaps = [1000 * (b - a) for a, b in pairwise(arrivals)]
        rgbd_gaps = [1000 * (b - a) for a, b in pairwise(rgbd_arrivals)]
        fused_gaps = [1000 * (b - a) for a, b in pairwise(fused_arrivals)]
        expired = expirations(ages, gaps, 1000 * (stopped - arrivals[-1]) if arrivals else 0.0, args.source)
        report = summary.report()
        seen = {"depth": True, "yolo_rgbd": people["poses_odom"] > 0, "fused": people["fused_people"] > 0}
        ok = (
            all(count == 1 for count in publishers.values())
            and seen[args.source]
            and report["moving_forecasts"] > 0
            and nonempty > 0
            and not invalid
            and controller == (args.mode == "mppi")
        )
        print(
            json.dumps(
                {
                    "mode": args.mode,
                    "source": args.source,
                    "limits_ms": {"arrival": ARRIVAL_MS[args.source], "expiry": EXPIRY_MS[args.source]},
                    **report,
                    "grid_steps_ns": dict(grid_steps),
                    "publishers": publishers,
                    "people": dict(people),
                    "sensor_ages_by_id": sensor_ages.report(),
                    "yolo_p95_ms": p95(detector_ms),
                    "rgbd_with_tf_p95_ms": p95(rgbd_ms),
                    "controller_subscribed": controller,
                    "valid_grids": len(ages),
                    "stale_or_invalid": invalid,
                    "nonempty": nonempty,
                    "max_between_rgbd_ms": round(max(rgbd_gaps), 2) if rgbd_gaps else None,
                    "max_between_fused_ms": round(max(fused_gaps), 2) if fused_gaps else None,
                    "max_between_grids_ms": round(max(gaps), 2) if gaps else None,
                    "grid_expirations": expired,
                    "age_p95_ms": p95(ages),
                    "observed": ok,
                    "continuous_after_first_grid": bool(ages)
                    and not expired
                    and not invalid,
                },
                indent=2,
            )
        )
        others = set(summary.sources) - {args.source}
        if others:
            print(f"The running forecaster uses {', '.join(map(str, sorted(others)))}. Add --source to match it.",
                  file=sys.stderr)
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
