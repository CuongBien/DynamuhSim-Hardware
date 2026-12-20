#!/usr/bin/python3
"""Jetson integration check, isolated shadow mode. No drivers, Nav2 or velocity topics."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from dynamuhsim_perception_msgs.msg import HumanDetectionArray
from geometry_msgs.msg import TransformStamped
from mecanum_social_grid.msg import TimedGrid
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray


RGB = "/camera/camera/color/image_raw"
DEPTH = "/camera/camera/aligned_depth_to_color/image_raw"
INFO = "/camera/camera/color/camera_info"
HUMANS = "/perception/human_detections"
GRID = "/shadow/grid"


def stop(process):
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def sample_publisher(node, path):
    """Move a real RGB test image across a synthetic plane at 1.6 m."""
    import cv2
    import numpy as np

    cv2.setNumThreads(1)
    image = cv2.imread(str(path))
    if image is None:
        raise ValueError(f"Cannot read {path}")
    image = cv2.cvtColor(cv2.resize(image, (640, 480)), cv2.COLOR_BGR2RGB)
    frame = "camera_color_optical_frame"
    static = StaticTransformBroadcaster(node)
    base, camera = TransformStamped(), TransformStamped()
    base.header.frame_id, base.child_frame_id = "odom", "base_footprint"
    base.transform.rotation.w = 1.0
    camera.header.frame_id, camera.child_frame_id = "base_footprint", frame
    camera.transform.translation.z = 0.21
    q = camera.transform.rotation
    q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
    static.sendTransform([base, camera])
    color_pub = node.create_publisher(Image, RGB, 2)
    depth_pub = node.create_publisher(Image, DEPTH, 2)
    info_pub = node.create_publisher(CameraInfo, INFO, 2)
    depth = Image(height=480, width=640, step=1280, encoding="16UC1",
                  data=np.full((480, 640), 1600, "<u2").tobytes())
    info = CameraInfo(height=480, width=640, k=[500., 0., 320., 0., 500., 240., 0., 0., 1.])
    count = 0

    def send():
        nonlocal count
        shift = abs(count % 60 - 30) * 4 - 60
        count += 1
        pixels = cv2.warpAffine(image, np.float32([[1, 0, shift], [0, 1, 0]]), (640, 480))
        color = Image(height=480, width=640, step=1920, encoding="rgb8", data=pixels.tobytes())
        color.header.frame_id = frame
        color.header.stamp = node.get_clock().now().to_msg()
        info.header = depth.header = color.header
        info_pub.publish(info)
        depth_pub.publish(depth)
        color_pub.publish(color)

    return node.create_timer(1 / 15, send)


def restore_static_tf(node, bag, offset):
    """A seek skips the latched camera extrinsics usually stored only at bag start."""
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    before = metadata["starting_time"]["nanoseconds_since_epoch"] + int(offset * 1e9)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=metadata["storage_identifier"]),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf_static"]))
    transforms = {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if stamp >= before:
            break
        if topic == "/tf_static":
            for tf in deserialize_message(data, TFMessage).transforms:
                transforms[tf.child_frame_id] = tf
    if transforms:
        StaticTransformBroadcaster(node).sendTransform(list(transforms.values()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path, help="RGB photo containing a person, synthetic depth and TF")
    source.add_argument("--bag", type=Path, help="Recorded color, aligned depth, color info, TF only")
    parser.add_argument("--seconds", type=int, default=12)
    parser.add_argument("--start", type=float, default=0, help="Start offset in seconds for --bag")
    parser.add_argument("--require-motion", action="store_true",
                        help="Also require a moving forecast and nonzero cost in a pedestrian bag")
    args = parser.parse_args()
    if args.start < 0 or (args.start and not args.bag):
        parser.error("Use a nonnegative offset with --bag")
    if args.seconds < 3:
        parser.error("Use at least 3 seconds")
    if not os.environ.get("ROS_DOMAIN_ID") or int(os.environ["ROS_DOMAIN_ID"]) == 0:
        parser.error("Choose an unused, nonzero test ROS_DOMAIN_ID")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    rclpy.init(args=[])
    node = rclpy.create_node("rgbd_shadow_test")
    processes = []
    counts = Counter()
    stamps = set()
    ages = []
    detector = []

    def detection(msg):
        counts["rgbd_frames"] += 1
        counts["person_boxes"] += len(msg.detections)
        counts["people_odom"] += sum(d.has_odom_pose for d in msg.detections)
        detector.append(msg.inference_time_ms)
        stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))

    def status(msg):
        state = json.loads(msg.data)
        assert state["source"] == "yolo_rgbd" and state["backend"] == "tensorrt"
        assert state["mode"] == "shadow"
        if state["detections"]:
            assert state["raster_backend"] == "cuda"
        assert 0 <= state["age_ms"] <= 250
        ages.append(state["age_ms"])
        for row in state["tracks"]:
            assert len(row["history"]) == 8 and len(row["nn"]) == 12
            counts["moving_predictions"] += int(not row["held"])

    grids = set()

    def grid(msg):
        assert msg.header.frame_id == "odom" and len(msg.data) == 13 * 120 * 120
        grids.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
        counts["nonzero_grids"] += int(any(msg.data))

    def view(msg):
        counts["forecast_views"] += int(any(m.ns == "forecast" for m in msg.markers))

    node.create_subscription(HumanDetectionArray, HUMANS, detection, 5)
    node.create_subscription(String, "/social/tracks", status, 5)
    node.create_subscription(TimedGrid, GRID, grid, qos_profile_sensor_data)
    node.create_subscription(MarkerArray, "/social/paths", view, 2)
    try:
        time.sleep(1)
        for topic in (RGB, DEPTH, INFO, HUMANS, GRID, "/social/grid", "/tf", "/tf_static",
                      "/cmd_vel", "/dynamuhsim/cmd_vel"):
            if node.count_publishers(topic):
                raise RuntimeError(f"Test domain already occupied: {topic}")
        processes.append(subprocess.Popen([
            "ros2", "launch", "mecanum_social_grid", "social_depth.launch.py",
            "social_backend:=tensorrt", "social_mode:=shadow", "rviz:=false",
            "use_sim_time:=" + ("true" if args.bag else "false"),
        ], start_new_session=True))
        deadline = time.monotonic() + 35
        while not (node.count_publishers(GRID) and node.count_publishers(HUMANS)):
            if time.monotonic() >= deadline or processes[0].poll() is not None:
                raise RuntimeError("Detector or forecaster did not start")
            rclpy.spin_once(node, timeout_sec=0.1)
        if args.bag:
            if args.start:
                restore_static_tf(node, args.bag, args.start)
            processes.append(subprocess.Popen([
                "ros2", "bag", "play", str(args.bag), "--disable-keyboard-controls",
                "--start-offset", str(args.start), "--clock", "100", "--playback-duration", str(args.seconds),
                "--topics", RGB, DEPTH, INFO, "/tf_static", "/tf",
            ], start_new_session=True))
        else:
            sample_publisher(node, args.image)
        deadline = time.monotonic() + args.seconds + (5 if args.bag else 0)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if args.bag and processes[-1].poll() is not None:
                assert processes[-1].returncode == 0
                break
        for topic in ("/social/grid", "/cmd_vel", "/dynamuhsim/cmd_vel"):
            assert node.count_publishers(topic) == 0
        assert node.count_publishers(HUMANS) == 1
        assert node.count_subscribers("/camera/camera/depth/image_rect_raw") == 0

        def p95(values):
            return round(sorted(values)[int(0.95 * (len(values) - 1))], 2) if values else None

        print(json.dumps({**counts, "input": "bag" if args.bag else "photo + synthetic depth/TF",
                          "grids": len(grids), "matching_stamps": len(grids & stamps),
                          "age_p95_ms": p95(ages), "yolo_p95_ms": p95(detector)}, indent=2), flush=True)
        assert grids & stamps and ages, "No fresh grid matching a YOLO RGB-D exposure"
        if args.image or args.require_motion:
            assert counts["people_odom"] and counts["nonzero_grids"]
            assert counts["moving_predictions"] and counts["forecast_views"]
    finally:
        for process in reversed(processes):
            stop(process)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
