"""Predict on E09 LiDAR tracks. This node publishes no velocity or motor commands."""

import json
import resource
import sys
from array import array
from pathlib import Path
from time import perf_counter

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from dynamuhsim_perception_msgs.msg import TrackedObjectArray
from markers import markers
from mecanum_social_grid.msg import TimedGrid
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from stgcnn_core import (
    MAX_AGE_NS,
    RADIUS,
    RESOLUTION,
    SIZE,
    Histories,
    Predictor,
    forecast,
    observations,
    raster,
)
from tf2_ros import Buffer, TransformException, TransformListener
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


class SocialLidar(Node):
    def __init__(self, predict):
        super().__init__("social_stgcnn")
        self.predict = predict
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.history = Histories()
        self.pending = None
        self.last_now = 0
        self.rejected = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.grid = self.create_publisher(TimedGrid, "social/grid", qos)
        self.mask = self.create_publisher(TimedGrid, "social/occupancy", qos)
        self.slice = self.create_publisher(OccupancyGrid, "social/slice", 1)
        self.paths = self.create_publisher(MarkerArray, "social/paths", 1)
        self.status = self.create_publisher(String, "social/tracks", 1)
        self.sub = self.create_subscription(
            TrackedObjectArray, "perception/tracked_objects", self.receive, 1
        )
        self.create_timer(0.01, self.process)
        self.get_logger().info(
            f"Social-STGCNN Full52 CPU: {self.sub.topic_name} -> {self.grid.topic_name}"
        )

    def reject(self, reason):
        self.rejected += 1
        self.get_logger().warning(reason, throttle_duration_sec=3.0)

    def receive(self, msg):
        now = self.get_clock().now().nanoseconds
        if now < self.last_now:
            self.history = Histories()
            self.pending = None
        self.last_now = now
        if msg.header.stamp.sec < 0 or msg.header.stamp.nanosec >= 1_000_000_000:
            self.reject("Malformed E09 timestamp")
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.count_publishers(self.sub.topic_name) > 1:
            self.history = Histories()
            self.pending = None
            self.reject(
                "Multiple E09 publishers. Use start_social_tracker:=false for an existing tracker."
            )
            return
        if (
            msg.header.frame_id != "odom"
            or stamp <= 0
            or not 0 <= now - stamp <= MAX_AGE_NS
        ):
            self.reject("Expected fresh E09 tracks in odom (age 0..250 ms)")
            return
        if stamp <= self.history.last_ns or (self.pending and stamp <= self.pending[0]):
            self.reject("Duplicate or out-of-order E09 timestamp")
            return
        # Keep only the newest scan while waiting for TF. Never block its executor.
        if self.pending:
            self.reject(
                "Superseded pending scan. Check odom -> base_footprint TF timing."
            )
        self.pending = stamp, msg
        self.process()

    def process(self):
        if self.pending is None:
            return
        stamp, msg = self.pending
        if not 0 <= self.get_clock().now().nanoseconds - stamp <= MAX_AGE_NS:
            self.pending = None
            self.reject("Expired waiting for odom -> base_footprint at E09 scan time")
            return
        try:
            tr = self.tf.lookup_transform(
                "odom", "base_footprint", Time.from_msg(msg.header.stamp)
            )
        except TransformException:
            return
        self.pending = None
        start = perf_counter()
        # E09 positions already use odom. TF only centers the rolling grid.
        pos = tr.transform.translation
        center = np.array([pos.x, pos.y])
        try:
            points = observations(msg.objects)
            ready, warm = self.history.update(stamp, center, points)
            paths, tracks = forecast(self.predict, ready, warm)
            origin, costs, mask = raster(center, paths)
        except ValueError as exc:
            self.reject(str(exc))
            return
        grid = grid_message(msg.header, origin, costs)
        age = self.get_clock().now().nanoseconds - stamp
        if not 0 <= age <= MAX_AGE_NS:
            self.reject("Forecast expired during computation")
            return
        self.grid.publish(grid)
        compute = (perf_counter() - start) * 1000
        if self.mask.get_subscription_count():
            self.mask.publish(grid_message(msg.header, origin, mask))
        if self.slice.get_subscription_count():
            view = OccupancyGrid(header=msg.header)
            view.info.width = view.info.height = SIZE
            view.info.resolution = RESOLUTION
            view.info.origin.position.x = grid.origin_x
            view.info.origin.position.y = grid.origin_y
            view.info.origin.orientation.w = 1.0
            view.data = array("b", costs[6].tobytes())
            self.slice.publish(view)
        if self.paths.get_subscription_count() or self.status.get_subscription_count():
            state = {
                "model": "stgcnn",
                "source": "e09_tracks",
                "field": "isotropic",
                "frame": "odom",
                "stamp": stamp * 1e-9,
                "tracks": tracks,
                "matched": 0,
                "input_count": len(msg.objects),
                "candidates": len(points),
                "warming": len(warm),
                "limited": len(points) - len(paths),
                "rejected": self.rejected,
                "age_ms": age / 1e6,
                "compute_ms": compute,
                "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
                / 1024,
            }
            if self.status.get_subscription_count():
                self.status.publish(String(data=json.dumps(state, allow_nan=False)))
            if self.paths.get_subscription_count():
                self.paths.publish(markers(msg.header, state, RADIUS))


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
                grid = grid_message(TrackedObjectArray().header, origin, costs)
                if len(grid.data) != 13 * SIZE * SIZE or not costs.any():
                    raise RuntimeError("Invalid grid")
                if i >= 5:
                    samples.append((perf_counter() - start) * 1000)
            print(f"CPU Full52 + grid, N={n}, p95={np.percentile(samples, 95):.2f} ms")
        print("Social-STGCNN self-test OK")
        return
    rclpy.init()
    node = SocialLidar(predict)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
