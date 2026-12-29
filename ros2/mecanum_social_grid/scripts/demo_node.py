"""Synthetic observations through the real tracker/ONNX; visualization topics only."""

import json
import signal
from array import array
from time import perf_counter

import numpy as np
import rclpy
from markers import markers
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Header, String
from ros_predictor import configured_predictor
from stgcnn_core import GST, RADIUS, RESOLUTION, SIZE, forecast, preview_slice
from stgcnn_node import dual_forecast, promote
from tracking import Tracker
from visualization_msgs.msg import MarkerArray


def observations(t, scenario):
    if scenario == "standing":
        return [[1.5, 0.0]]
    if scenario == "turning":
        return [[1.6 + 0.6 * np.cos(t * 0.65), 0.9 * np.sin(t * 0.65)]]
    if scenario == "crossing":
        return [[1.3, 1.25 * np.sin(t * 0.5)], [2.0, -1.25 * np.sin(t * 0.5)]]
    raise ValueError("scenario must be crossing, turning or standing")


class SocialDemo(Node):
    def __init__(self):
        super().__init__("social_prediction_demo")
        self.scenario = self.declare_parameter("scenario", "crossing").value
        observations(0, self.scenario)
        self.predict = configured_predictor(self)
        self.profile = self.predict.profile
        self.tracker = Tracker(self.profile.history_ns)
        self.started = None
        # Absolute demo namespace is intentional: this node cannot feed the live critic.
        self.paths = self.create_publisher(MarkerArray, "/demo/social/paths", 1)
        self.slice = self.create_publisher(OccupancyGrid, "/demo/social/slice", 1)
        self.status = self.create_publisher(String, "/demo/social/tracks", 1)
        self.create_timer(0.1, self.tick)
        self.get_logger().info("SYNTHETIC observations. Visualization only, no Nav2 or motor commands.")

    def tick(self):
        when = self.get_clock().now()
        stamp = when.nanoseconds
        if self.started is None or (self.tracker.time is not None and stamp <= self.tracker.time):
            self.started = stamp
            self.tracker = Tracker(self.profile.history_ns)
        t = (stamp - self.started) * 1e-9
        start = perf_counter()
        ready, warm = self.tracker.step(stamp, np.zeros(2), observations(t, self.scenario))
        if self.profile is GST:
            ready, warm = promote(self.tracker, stamp, ready, warm)
        if self.profile.joint:
            paths, covs, tracks, _ = dual_forecast(self.predict, self.tracker, stamp, ready, warm)
            origin, costs, _ = self.predict.raster(np.zeros(2), paths, covs, with_mask=False)
        else:
            if self.predict.stateful:
                self.predict.observe(self.tracker)
            paths, tracks = forecast(self.predict, ready, warm, t=stamp)
            origin, costs, _ = self.predict.raster(np.zeros(2), paths, with_mask=False)
        state = {
            **self.profile.status(),
            "source": "synthetic", "mode": "demo",
            "backend": self.predict.backend,
            "scenario": self.scenario, "frame": "odom", "stamp": stamp * 1e-9,
            "base_xy": [0.0, 0.0], "tracks": tracks, "warming": len(warm),
            "warming_tracks": [{"id": key, "xy": xy.tolist()} for key, xy in warm.items()],
            "age_ms": (self.get_clock().now().nanoseconds - stamp) / 1e6,
            "compute_ms": (perf_counter() - start) * 1000,
        }
        header = Header(stamp=when.to_msg(), frame_id="odom")
        self.paths.publish(markers(header, state, RADIUS))
        view = OccupancyGrid(header=header)
        view.info.width = view.info.height = SIZE
        view.info.resolution = RESOLUTION
        view.info.origin.position.x, view.info.origin.position.y = map(float, origin)
        view.info.origin.orientation.w = 1.0
        view.data = array("b", preview_slice(costs, self.profile.step_ns).tobytes())
        self.slice.publish(view)
        self.status.publish(String(data=json.dumps(state, allow_nan=False)))


def main():
    rclpy.init()
    node = SocialDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
        node.predict.close()


if __name__ == "__main__":
    main()
