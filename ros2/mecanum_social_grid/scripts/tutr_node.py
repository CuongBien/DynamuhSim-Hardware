"""Predict from E09 YOLO26n RGB-D person detections in odom. Publishes no velocity commands."""

import json
import resource
import signal
import sys
from array import array
from collections import deque
from pathlib import Path
from time import perf_counter

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from dynamuhsim_perception_msgs.msg import HumanDetectionArray
from markers import markers
from mecanum_social_grid.msg import TimedGrid
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener
from tracking import Tracker
from tutr_core import (
    MAX_AGE_NS,
    MAX_TRACKS,
    RADIUS,
    RESOLUTION,
    SIZE,
    Predictor,
    forecast,
    raster,
)
from visualization_msgs.msg import MarkerArray

DETECTIONS_TOPIC = "perception/human_detections"
FRAME = "odom"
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


def people(msg):
    """Odom XY of YOLO persons. Positions are already in odom; never apply a TF again."""
    if msg.header.frame_id != FRAME:
        raise ValueError(f"Expected detections in {FRAME}, received {msg.header.frame_id!r}")
    persons = [d for d in msg.detections if d.class_id == 0 and d.class_name == "person"]
    points = [(d.position_odom.x, d.position_odom.y) for d in persons if d.has_odom_pose]
    if persons and not points:
        raise ValueError("Person detections have no odom pose. Check camera -> odom TF.")
    data = np.asarray(points, dtype=float).reshape(-1, 2)
    if not np.isfinite(data).all():
        raise ValueError("Non-finite person position")
    return data, len(persons)


class SocialRgbd(Node):
    def __init__(self, predict):
        super().__init__("social_tutr")
        self.predict = predict
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.last_now = 0
        self.rejected = 0
        self.reset_stream()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.grid = self.create_publisher(TimedGrid, "social/grid", qos)
        self.mask = self.create_publisher(TimedGrid, "social/occupancy", qos)
        self.slice = self.create_publisher(OccupancyGrid, "social/slice", 1)
        self.paths = self.create_publisher(MarkerArray, "social/paths", 1)
        self.status = self.create_publisher(String, "social/tracks", 1)
        # The E09 detector publishes RELIABLE with depth 10, one array per camera frame.
        self.detections = self.create_subscription(
            HumanDetectionArray,
            DETECTIONS_TOPIC,
            self.receive,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_timer(0.01, self.process)
        self.create_timer(1.0, self.watchdog)
        self.get_logger().info(
            f"RGB-D YOLO26n + TUTR Full52 CPU: {self.detections.topic_name} -> {self.grid.topic_name}"
        )

    def reset_stream(self):
        self.tracker = Tracker()
        self.pending = deque(maxlen=5)
        self.last_stamp = 0
        self.last_arrival = None

    def now_ns(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_now:
            self.reset_stream()
        self.last_now = now
        return now

    def reject(self, reason):
        self.rejected += 1
        self.get_logger().warning(reason, throttle_duration_sec=3.0)

    def watchdog(self):
        now = self.now_ns()
        if self.last_arrival is None or now - self.last_arrival > 1_000_000_000:
            self.get_logger().warning(
                f"No fresh {self.detections.topic_name}. Check human_detector_node, "
                "its TensorRT engine and aligned depth from the D435i.",
                throttle_duration_sec=5.0,
            )

    def receive(self, msg):
        now = self.now_ns()
        if msg.header.stamp.sec < 0 or msg.header.stamp.nanosec >= 1_000_000_000:
            self.reject("Malformed detection timestamp")
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= 0 or not 0 <= now - stamp <= MAX_AGE_NS:
            self.reject("Expected fresh detections in the ROS clock (age 0..250 ms)")
            return
        if stamp <= self.last_stamp:
            self.reject("Duplicate or out-of-order detection timestamp")
            return
        if self.count_publishers(self.detections.topic_name) > 1:
            self.reset_stream()
            self.reject("Multiple detection publishers. Run only one human_detector_node.")
            return
        try:
            points, persons = people(msg)
        except ValueError as exc:
            self.reject(str(exc))
            return
        self.last_stamp = stamp
        self.last_arrival = now
        self.pending.append((stamp, msg, points, persons))
        self.process()

    def process(self):
        now = self.now_ns()
        while self.pending and now - self.pending[0][0] > MAX_AGE_NS:
            self.pending.popleft()
            self.reject("Detections expired waiting for odom -> base_footprint TF.")
        if not self.pending:
            return
        # Odometry may lag. Use the newest frame whose robot pose is known, without blocking.
        for stamp, msg, points, persons in reversed(self.pending):
            try:
                base = self.tf.lookup_transform(FRAME, BASE, Time.from_msg(msg.header.stamp))
                break
            except TransformException:
                continue
        else:
            return
        while self.pending and self.pending[0][0] <= stamp:
            self.pending.popleft()
        # Bound work on 30 FPS streams while keeping E09's normal 15 FPS.
        if self.tracker.time is not None and stamp - self.tracker.time < 55_000_000:
            return

        start = perf_counter()
        p = base.transform.translation
        center = np.array([p.x, p.y])
        try:
            ready, warm = self.tracker.step(stamp, center, points)
            paths, tracks = forecast(self.predict, ready, warm)
            origin, costs, mask = raster(center, paths)
        except ValueError as exc:
            self.reject(str(exc))
            return
        header = Header(stamp=msg.header.stamp, frame_id=FRAME)
        grid = grid_message(header, origin, costs)
        age = self.get_clock().now().nanoseconds - stamp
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
            state = self.state(msg, stamp, center, base, tracks, warm, points, persons)
            state.update(age_ms=age / 1e6, compute_ms=compute)
            if self.status.get_subscription_count():
                self.status.publish(String(data=json.dumps(state, allow_nan=False)))
            if self.paths.get_subscription_count():
                self.paths.publish(markers(header, state, RADIUS))

    def state(self, msg, stamp, center, base, tracks, warm, points, persons):
        height = None
        if msg.camera_frame_id:
            try:
                cam = self.tf.lookup_transform(
                    FRAME, msg.camera_frame_id, Time.from_msg(msg.header.stamp)
                )
                height = round(
                    cam.transform.translation.z - base.transform.translation.z, 4
                )
            except TransformException:
                pass
        return {
            "model": "tutr",
            "source": "rgbd",
            "detector": "yolo26n",
            "field": "isotropic",
            "frame": FRAME,
            "stamp": stamp * 1e-9,
            "base_xy": center.tolist(),
            "tracks": tracks,
            "heights_m": {msg.camera_frame_id: height},
            "sensors": {
                "rgbd": {
                    "frame": msg.camera_frame_id,
                    "height_m": height,
                    "persons": persons,
                    "with_odom_pose": len(points),
                    "inference_ms": float(msg.inference_time_ms),
                    "processing_ms": float(msg.processing_time_ms),
                }
            },
            "detections": len(points),
            "matched": 0,
            "skew_s": 0.0,
            "warming": len(warm),
            "dropped": max(0, len(points) - MAX_TRACKS),
            "rejected": self.rejected,
            "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
        }


# Reference from the AI repository (social_mppi.models.Predictor("tutr")) on the same ONNX.
SELF_TEST = [[1.601912, 1.5041178], [2.2609627, 2.1396072]]


def main():
    model = Path(get_package_share_directory("mecanum_social_grid")) / "model" / "tutr.onnx"
    predict = Predictor(model)
    if sys.argv[1:] == ["--self-test"]:
        sample = np.arange(32).reshape(2, 8, 2) * 0.04
        futures, modes = predict(sample)
        np.testing.assert_allclose(futures[:, -1], SELF_TEST, atol=1e-4)
        np.testing.assert_equal(modes, [41, 41])
        for n in (1, 4, 12):
            h = {str(i): sample[i % 2] + 0.5 * i for i in range(n)}
            samples = []
            for i in range(25):
                start = perf_counter()
                paths, _ = forecast(predict, h, {})
                origin, costs, _ = raster(np.zeros(2), paths)
                grid = grid_message(Header(frame_id=FRAME), origin, costs)
                if len(grid.data) != 13 * SIZE * SIZE or not costs.any():
                    raise RuntimeError("Invalid grid")
                if i >= 5:
                    samples.append((perf_counter() - start) * 1000)
            print(f"CPU TUTR Full52 + grid, N={n}, p95={np.percentile(samples, 95):.2f} ms")
        print(f"HumanDetectionArray interface: {HumanDetectionArray.__module__}")
        print("TUTR self-test OK")
        return
    rclpy.init()
    node = SocialRgbd(predict)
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
