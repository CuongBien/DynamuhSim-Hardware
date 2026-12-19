"""Fuse raw RPLIDAR C1 /scan with raw D435i depth in odom, forecast with Social-STGCNN.

This node publishes a time-indexed cost grid and diagnostics only. It never publishes
velocity or motor commands.
"""

import json
import resource
import signal
import sys
from array import array
from pathlib import Path
from time import perf_counter

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from depth_geometry import read_depth, transform
from lidar_geometry import (
    MAX_AGE_NS,
    Pairer,
    drop_self_hits,
    fuse,
    read_scan,
    scan_span,
    stamp_ns,
)
from markers import markers
from mecanum_social_grid.msg import TimedGrid
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Header, String
from stgcnn_core import RADIUS, RESOLUTION, SIZE, Predictor, forecast, raster
from tf2_ros import Buffer, TransformException, TransformListener
from tracking import Tracker
from visualization_msgs.msg import MarkerArray

DEPTH_TOPIC = "camera/camera/depth/image_rect_raw"
INFO_TOPIC = "camera/camera/depth/camera_info"
SCAN_TOPIC = "scan"
ODOM = "odom"
BASE = "base_footprint"


def grid_message(header, origin, data):
    return TimedGrid(
        header=header,
        origin_x=float(origin[0]),
        origin_y=float(origin[1]),
        resolution=RESOLUTION,
        width=SIZE,
        height=SIZE,
        cost_scale=1.0,
        data=array("B", data.tobytes()),
    )


def pose(tf):
    p, q = tf.translation, tf.rotation
    return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def well_formed(msg):
    return (
        bool(msg.header.frame_id)
        and not msg.header.frame_id.startswith("/")
        and msg.header.stamp.sec >= 0
        and msg.header.stamp.nanosec < 1_000_000_000
        and (msg.header.stamp.sec or msg.header.stamp.nanosec)
    )


class SocialFusion(Node):
    def __init__(self, predict):
        super().__init__("social_fusion")
        self.predict = predict
        self.dilate = self.declare_parameter("depth_dilate", True).value
        # E09 dynamic_perception.yaml: C1 with inverted:=false reverses beam time.
        self.reverse = self.declare_parameter("reverse_beam_time", True).value
        self.half_length = self.declare_parameter("self_half_length", 0.145).value
        self.half_width = self.declare_parameter("self_half_width", 0.125).value
        if not (0 <= self.half_length < 0.5 and 0 <= self.half_width < 0.5):
            raise ValueError("Self-hit box must be within 0.5 m of base_footprint")
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.last_now = 0
        self.rejected = 0
        self.degraded = {"lidar": 0, "depth": 0}
        self.reset_stream()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.grid = self.create_publisher(TimedGrid, "social/grid", qos)
        self.mask = self.create_publisher(TimedGrid, "social/occupancy", qos)
        self.slice = self.create_publisher(OccupancyGrid, "social/slice", 1)
        self.paths = self.create_publisher(MarkerArray, "social/paths", 1)
        self.status = self.create_publisher(String, "social/tracks", 1)
        self.calibration = self.create_subscription(
            CameraInfo, INFO_TOPIC, self.receive_info, qos_profile_sensor_data
        )
        self.images = self.create_subscription(
            Image, DEPTH_TOPIC, self.receive_depth, qos_profile_sensor_data
        )
        self.scans = self.create_subscription(
            LaserScan, SCAN_TOPIC, self.receive_scan, qos_profile_sensor_data
        )
        self.create_timer(1.0, self.match_image_qos)
        self.match_image_qos()
        self.create_timer(0.015, self.process)
        self.get_logger().info(
            f"LiDAR + depth fusion + Social-STGCNN Full52 CPU: {self.scans.topic_name} "
            f"+ {self.images.topic_name} -> {self.grid.topic_name} "
            f"(reverse_beam_time={self.reverse})"
        )

    def match_image_qos(self):
        # The D435i may start after this node. Large Z16 images can lose fragments
        # with best effort. Request retransmission only when the publisher offers it.
        endpoints = self.get_publishers_info_by_topic(self.images.topic_name)
        if len(endpoints) != 1:
            return
        policy = endpoints[0].qos_profile.reliability
        if policy not in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT):
            return
        if policy != self.images.qos_profile.reliability:
            self.destroy_subscription(self.images)
            # Calibration belongs to a separate stream and may be published only once.
            self.pairer.queues["depth"].clear()
            self.pairer.pending = None
            self.tracker = Tracker()
            self.images = self.create_subscription(
                Image, DEPTH_TOPIC, self.receive_depth, QoSProfile(depth=3, reliability=policy)
            )
            self.get_logger().info(f"Matched depth publisher QoS: {policy.name}")

    def reset_stream(self):
        self.tracker = Tracker()
        self.pairer = Pairer()
        self.info = None
        self.last_stamp = {"lidar": 0, "depth": 0}

    def now_ns(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_now:
            self.reset_stream()
        self.last_now = now
        return now

    def reject(self, reason):
        self.rejected += 1
        self.get_logger().warning(reason, throttle_duration_sec=3.0)

    def receive_info(self, msg):
        prev = self.info
        if prev is not None and (
            prev.header.frame_id != msg.header.frame_id
            or (prev.width, prev.height) != (msg.width, msg.height)
            or not np.array_equal(prev.p, msg.p)
        ):
            self.reset_stream()
        self.info = msg

    def receive_depth(self, msg):
        self.receive("depth", msg, (self.images, self.calibration))

    def receive_scan(self, msg):
        self.receive("lidar", msg, (self.scans,))

    def receive(self, key, msg, subs):
        now = self.now_ns()
        if not well_formed(msg):
            self.reject(f"Malformed {key} frame or timestamp")
            return
        stamp = stamp_ns(msg)
        if not 0 <= now - stamp <= MAX_AGE_NS:
            self.reject(f"Expected fresh {key} in the ROS clock (age 0..250 ms)")
            return
        if stamp <= self.last_stamp[key]:
            self.reject(f"Duplicate or out-of-order {key} timestamp")
            return
        if any(self.count_publishers(sub.topic_name) > 1 for sub in subs):
            self.reset_stream()
            self.reject(f"Multiple {key} publishers. Run only one driver per sensor.")
            return
        try:
            self.pairer.add(key, msg)
        except ValueError as exc:
            self.reject(f"{key}: {exc}")
            return
        self.last_stamp[key] = stamp
        self.process()

    def lookup(self, frame, ns):
        return pose(self.tf.lookup_transform(ODOM, frame, Time(nanoseconds=ns)).transform)

    def process(self):
        now = self.now_ns()
        item = self.pairer.next(now)
        if item is None:
            return
        t, scan, image, skew = item
        if now - t > MAX_AGE_NS:
            self.pairer.consume(t)
            self.reject("Fused pair expired. Check odom TF at scan and image time.")
            return
        start = perf_counter()
        try:
            robot, _ = pose(self.tf.lookup_transform(ODOM, BASE, Time(nanoseconds=t)).transform)
            optical = self.lookup(image.header.frame_id, stamp_ns(image)) if image else None
            laser = self.lookup(scan.header.frame_id, stamp_ns(scan))
            if scan_span(scan):
                self.lookup(scan.header.frame_id, stamp_ns(scan) + scan_span(scan))
            mount = pose(self.tf.lookup_transform(BASE, scan.header.frame_id, Time()).transform)
        except (TransformException, ValueError):
            # Retry the same pair on the next tick while odometry catches up.
            return
        self.pairer.consume(t)
        center = robot[:2]
        errors = {}
        try:
            ranges = drop_self_hits(scan, mount, self.half_length, self.half_width)
            a = read_scan(scan, self.lookup, self.reverse, ranges)
        except (TransformException, ValueError) as exc:
            errors["lidar"], a = str(exc), np.empty((0, 2))
        try:
            if image is None:
                raise ValueError("no depth frame within 60 ms of the scan")
            b = read_depth(image, self.info, optical, robot[2], self.dilate)
        except ValueError as exc:
            errors["depth"], b = str(exc), np.empty((0, 2))
        if len(errors) == 2:
            self.reject(f"Both sensors unusable: {errors}")
            return
        for key, reason in errors.items():
            # Keep forecasting from the other sensor rather than drop the grid.
            self.degraded[key] += 1
            self.get_logger().warning(
                f"Fusion degraded, {key} skipped: {reason}", throttle_duration_sec=3.0
            )
        points, matched = fuse(a, b)
        sensed = perf_counter()
        if self.tracker.time is not None and t <= self.tracker.time:
            return
        try:
            ready, warm = self.tracker.step(t, center, points)
            paths, tracks = forecast(self.predict, ready, warm)
            origin, costs, mask = raster(center, paths)
        except ValueError as exc:
            self.reject(str(exc))
            return
        header = Header(stamp=Time(nanoseconds=t).to_msg(), frame_id=ODOM)
        grid = grid_message(header, origin, costs)
        age = self.get_clock().now().nanoseconds - t
        if not 0 <= age <= MAX_AGE_NS:
            self.reject("Forecast expired during computation")
            return
        self.grid.publish(grid)
        compute = (perf_counter() - start) * 1000
        if self.mask.get_subscription_count():
            self.mask.publish(grid_message(header, origin, mask))
        if self.slice.get_subscription_count():
            view = OccupancyGrid(header=header)
            view.info.width = view.info.height = SIZE
            view.info.resolution = RESOLUTION
            view.info.origin.position.x = grid.origin_x
            view.info.origin.position.y = grid.origin_y
            view.info.origin.orientation.w = 1.0
            view.data = array("b", costs[6].tobytes())
            self.slice.publish(view)
        if self.paths.get_subscription_count() or self.status.get_subscription_count():
            camera_height = None if optical is None else float(optical[0][2] - robot[2])
            lidar_height = float(laser[0][2] - robot[2])
            tilt = float(np.degrees(np.arccos(min(1.0, abs(laser[1].as_matrix()[2, 2])))))
            sensing_ms = (sensed - start) * 1000
            state = {
                "model": "stgcnn",
                "source": "fusion",
                "detector": "geometry",
                "field": "isotropic",
                "frame": ODOM,
                "stamp": t * 1e-9,
                "base_xy": center.tolist(),
                "tracks": tracks,
                "heights_m": {scan.header.frame_id: lidar_height},
                "sensors": {
                    "lidar": {
                        "frame": scan.header.frame_id,
                        "height_m": lidar_height,
                        "tilt_deg": tilt,
                        "beams": len(scan.ranges),
                        "span_s": scan_span(scan) * 1e-9,
                        "reverse_beam_time": self.reverse,
                        "candidates": len(a),
                        "error": errors.get("lidar"),
                    },
                    "depth": {
                        "frame": image.header.frame_id if image else None,
                        "height_m": camera_height,
                        "image_wh": [image.width, image.height] if image else None,
                        "encoding": image.encoding if image else None,
                        "dilate": self.dilate,
                        "candidates": len(b),
                        "error": errors.get("depth"),
                    },
                },
                "detections": len(points),
                "matched": matched,
                "skew_s": skew,
                "degraded": dict(self.degraded),
                "warming": len(warm),
                "dropped": len(points) - len(paths),
                "rejected": self.rejected,
                "age_ms": age / 1e6,
                "sensing_ms": sensing_ms,
                "tracking_to_grid_ms": compute - sensing_ms,
                "compute_ms": compute,
                "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
            }
            if image is not None:
                state["heights_m"][image.header.frame_id] = camera_height
            if self.status.get_subscription_count():
                self.status.publish(String(data=json.dumps(state, allow_nan=False)))
            if self.paths.get_subscription_count():
                self.paths.publish(markers(header, state, RADIUS))


def self_test(predict):
    # Also exercise the native ROS message bindings in the deployed interpreter.
    sample = np.arange(32).reshape(2, 8, 2) * 0.04
    np.testing.assert_allclose(
        predict(sample)[:, -1],
        [[1.5888495, 1.4093304], [2.2176466, 2.0816998]],
        atol=1e-4,
    )
    for n in (1, 4, 12):
        h = {str(i): sample[i % 2] for i in range(n)}
        samples = []
        for i in range(55):
            begin = perf_counter()
            paths, _ = forecast(predict, h, {})
            origin, costs, _ = raster(np.zeros(2), paths)
            grid = grid_message(Header(frame_id=ODOM), origin, costs)
            if len(grid.data) != 13 * SIZE * SIZE or not costs.any():
                raise RuntimeError("Invalid grid")
            if i >= 5:
                samples.append((perf_counter() - begin) * 1000)
        print(f"CPU Full52 + grid, N={n}, p95={np.percentile(samples, 95):.2f} ms")
    print("Fusion Social-STGCNN self-test OK")


def main():
    model = Path(get_package_share_directory("mecanum_social_grid")) / "model" / "stgcnn.onnx"
    predict = Predictor(model)
    if sys.argv[1:] == ["--self-test"]:
        self_test(predict)
        return
    rclpy.init()
    node = SocialFusion(predict)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # The terminal and launch can both deliver SIGINT during teardown.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
