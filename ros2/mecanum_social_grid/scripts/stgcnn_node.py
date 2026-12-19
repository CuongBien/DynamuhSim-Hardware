"""Predict from raw D435i depth in odom. This node publishes no velocity or motor commands."""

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
from depth_geometry import read_depth, transform
from markers import markers
from mecanum_social_grid.msg import TimedGrid
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String
from stgcnn_core import (
    MAX_AGE_NS,
    RADIUS,
    RESOLUTION,
    SIZE,
    Predictor,
    forecast,
    raster,
)
from tf2_ros import Buffer, TransformException, TransformListener
from tracking import Tracker
from visualization_msgs.msg import MarkerArray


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


DEPTH_TOPIC = "camera/camera/depth/image_rect_raw"


class SocialDepth(Node):
    def __init__(self, predict):
        super().__init__("social_stgcnn")
        self.predict = predict
        self.mode = self.declare_parameter("social_mode", "shadow").value
        self.dilate = self.declare_parameter("depth_dilate", True).value
        self.last_center = [0.0, 0.0]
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
        self.calibration = self.create_subscription(
            CameraInfo,
            "camera/camera/depth/camera_info",
            self.receive_info,
            qos_profile_sensor_data,
        )
        self.images = self.create_subscription(
            Image, DEPTH_TOPIC, self.receive, qos_profile_sensor_data
        )
        self.create_timer(1.0, self.match_image_qos)
        self.match_image_qos()
        self.create_timer(0.01, self.process)
        self.create_timer(0.05, self.report_waiting)
        self.get_logger().info(
            f"Depth + Social-STGCNN Full52 backend={predict.backend}: {self.images.topic_name} -> {self.grid.topic_name}"
        )

    def report_waiting(self):
        now = self.now_ns()
        if self.last_output_stamp is not None and 0 <= now - self.last_output_stamp <= MAX_AGE_NS:
            return
        if not self.paths.get_subscription_count():
            return
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id="odom")
        state = {
            "base_xy": self.last_center, "tracks": [], "mode": self.mode,
            "backend": self.predict.backend,
            "health": "WAITING for fresh depth + CameraInfo + odom TF" if self.last_output_stamp is None
                      else "STALE INPUT - no valid social forecast",
        }
        self.paths.publish(markers(header, state, RADIUS))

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
            self.pending.clear()
            self.tracker = Tracker()
            self.images = self.create_subscription(
                Image,
                DEPTH_TOPIC,
                self.receive,
                QoSProfile(depth=3, reliability=policy),
            )
            self.get_logger().info(f"Matched depth publisher QoS: {policy.name}")

    def reset_stream(self):
        self.last_output_stamp = None
        self.tracker = Tracker()
        self.pending = deque(maxlen=5)
        self.info = None
        self.last_stamp = 0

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

    def receive(self, msg):
        now = self.now_ns()
        if (
            not msg.header.frame_id
            or msg.header.frame_id.startswith("/")
            or msg.header.stamp.sec < 0
            or msg.header.stamp.nanosec >= 1_000_000_000
        ):
            self.reject("Malformed depth frame or timestamp")
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= 0 or not 0 <= now - stamp <= MAX_AGE_NS:
            self.reject("Expected fresh depth in the ROS clock (age 0..250 ms)")
            return
        if stamp <= self.last_stamp:
            self.reject("Duplicate or out-of-order depth timestamp")
            return
        if any(
            self.count_publishers(sub.topic_name) > 1
            for sub in (self.images, self.calibration)
        ):
            self.reset_stream()
            self.reject("Multiple depth publishers. Run only one RealSense driver.")
            return
        self.last_stamp = stamp
        self.pending.append((stamp, msg))
        self.process()

    def process(self):
        now = self.now_ns()
        while self.pending and now - self.pending[0][0] > MAX_AGE_NS:
            self.pending.popleft()
            self.reject("Depth expired. Check CameraInfo and odom TF at image time.")
        if not self.pending or self.info is None:
            return

        # Odometry may lag by more than one frame. Pick the newest transformable
        # image, retaining newer ones for a later timer tick without blocking TF.
        for stamp, msg in reversed(self.pending):
            when = Time.from_msg(msg.header.stamp)
            try:
                base = self.tf.lookup_transform("odom", "base_footprint", when)
                camera = self.tf.lookup_transform("odom", msg.header.frame_id, when)
                break
            except TransformException:
                continue
        else:
            return
        # Bound work on 30 FPS streams while keeping E09's normal 15 FPS.
        while self.pending and self.pending[0][0] <= stamp:
            self.pending.popleft()
        if self.tracker.time is not None and stamp - self.tracker.time < 55_000_000:
            return

        start = perf_counter()
        try:
            robot, _ = pose(base.transform)
            center = robot[:2]
            optical = pose(camera.transform)
            points = read_depth(msg, self.info, optical, robot[2], self.dilate)
            sensed = perf_counter()
            ready, warm = self.tracker.step(stamp, center, points)
            paths, tracks = forecast(self.predict, ready, warm)
            origin, costs, mask = raster(center, paths)
        except ValueError as exc:
            self.reject(str(exc))
            return
        header = Header(stamp=msg.header.stamp, frame_id="odom")
        grid = grid_message(header, origin, costs)
        age = self.get_clock().now().nanoseconds - stamp
        if not 0 <= age <= MAX_AGE_NS:
            self.reject("Forecast expired during computation")
            return
        self.grid.publish(grid)
        self.last_output_stamp = stamp
        self.last_center = center.tolist()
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
            height = float(optical[0][2] - robot[2])
            sensing_ms = (sensed - start) * 1000
            state = {
                "model": "stgcnn",
                "backend": self.predict.backend,
                "mode": self.mode,
                "source": "depth",
                "detector": "geometry",
                "field": "isotropic",
                "frame": "odom",
                "stamp": stamp * 1e-9,
                "base_xy": center.tolist(),
                "tracks": tracks,
                "warming_tracks": [{"id": key, "xy": xy.tolist()} for key, xy in warm.items()],
                "heights_m": {msg.header.frame_id: height},
                "sensors": {
                    "depth": {
                        "frame": msg.header.frame_id,
                        "height_m": height,
                        "image_wh": [msg.width, msg.height],
                        "encoding": msg.encoding,
                        "dilate": self.dilate,
                        "candidates": len(points),
                    }
                },
                "detections": len(points),
                "matched": 0,  # single sensor, no fusion
                "skew_s": 0.0,
                "warming": len(warm),
                "dropped": len(points) - len(paths),
                "rejected": self.rejected,
                "age_ms": age / 1e6,
                "sensing_ms": sensing_ms,
                "tracking_to_grid_ms": compute - sensing_ms,
                "compute_ms": compute,
                "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
                / 1024,
            }
            if self.status.get_subscription_count():
                self.status.publish(String(data=json.dumps(state, allow_nan=False)))
            if self.paths.get_subscription_count():
                self.paths.publish(markers(header, state, RADIUS))


def main():
    model = (
        Path(get_package_share_directory("mecanum_social_grid"))
        / "model"
        / "stgcnn.onnx"
    )
    predict = Predictor(model)
    if sys.argv[1:] == ["--self-test"]:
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
                start = perf_counter()
                paths, _ = forecast(predict, h, {})
                origin, costs, _ = raster(np.zeros(2), paths)
                grid = grid_message(Header(frame_id="odom"), origin, costs)
                if len(grid.data) != 13 * SIZE * SIZE or not costs.any():
                    raise RuntimeError("Invalid grid")
                if i >= 5:
                    samples.append((perf_counter() - start) * 1000)
            print(f"{predict.backend} Full52 + grid, N={n}, p95={np.percentile(samples, 95):.2f} ms")
        print("Social-STGCNN self-test OK")
        predict.close()
        return
    rclpy.init()
    node = SocialDepth(predict)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # The terminal and launch can both deliver SIGINT during teardown.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
        predict.close()


if __name__ == "__main__":
    main()
