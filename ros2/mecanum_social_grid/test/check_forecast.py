"""Offline tests for the depth pipeline. No ROS graph or hardware required."""

import json
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tf2_ros import TransformException

PKG = Path(__file__).resolve().parents[1]
TEST_BACKEND = os.environ.get("DYNAMUHSIM_TEST_BACKEND", "cpu")
sys.path.insert(0, str(PKG / "scripts"))
from depth_geometry import read_depth, transform
from stgcnn_core import STEP_NS, Predictor, forecast, graph, raster
from stgcnn_node import SocialDepth
from tracking import Tracker, assign
from markers import markers
from demo_node import observations

OPTICAL = "camera_depth_optical_frame"
ROTATION = [-0.5, 0.5, -0.5, 0.5]
CAMERA = transform([0, 0, 0.21], ROTATION)


def scene(x=1.6, y=0, stamp=1_000_000_000, dtype="<u2", padding=0):
    # Only the bottom part of a pedestrian is visible above a low camera.
    im = np.full((480, 640 + padding), 4.0, np.float32)
    im[:250, :640][:, abs((np.arange(640) - 320) * x / 350 + y) < 0.18] = x
    if dtype.endswith("u2"):
        im *= 1000
    data = im.astype(dtype)
    header = Header(frame_id=OPTICAL)
    header.stamp.sec, header.stamp.nanosec = divmod(stamp, 10**9)
    image = Image(
        header=header,
        height=480,
        width=640,
        encoding="16UC1" if dtype.endswith("u2") else "32FC1",
        is_bigendian=int(dtype.startswith(">")),
        step=data.strides[0],
        data=data.tobytes(),
    )
    info = CameraInfo(
        header=header,
        height=480,
        width=640,
        p=[350.0, 0.0, 320.0, 0.0, 0.0, 350.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0],
    )
    return image, info


class DepthTests(unittest.TestCase):
    def test_cropped_and_padded(self):
        for x in (1.5, 1.6, 1.7):
            for y in (-0.3, 0.0, 0.3):
                for dtype in ("<u2", ">u2", "<f4"):
                    image, info = scene(x, y, dtype=dtype, padding=2)
                    points = read_depth(image, info, CAMERA, 0.0)
                    np.testing.assert_allclose(points, [[x, y]], atol=0.025)

    def test_floor_and_missing(self):
        image, info = scene()
        floor = np.full((480, 640), 4000, dtype="<u2")
        floor[260:] = (210 * 350 / (np.arange(260, 480) - 240))[:, None]
        image.data = floor.tobytes()
        self.assertEqual(len(read_depth(image, info, CAMERA, 0.0)), 0)
        image.data = bytes(len(image.data))
        with self.assertRaises(ValueError):
            read_depth(image, info, CAMERA, 0.0)

    def test_invalid_inputs(self):
        for field, value in [
            ("step", 4),
            ("width", 320),
            ("encoding", "rgb8"),
            ("data", b""),
        ]:
            image, info = scene()
            setattr(image, field, value)
            with self.assertRaises(ValueError):
                read_depth(image, info, CAMERA, 0.0)
        image, info = scene()
        with self.assertRaises(ValueError):
            read_depth(image, None, CAMERA, 0.0)
        info.header = Header(frame_id="camera_color_optical_frame")
        with self.assertRaises(ValueError):
            read_depth(image, info, CAMERA, 0.0)
        for i, value in [(0, 0.0), (5, float("nan")), (3, 0.1), (7, 0.1)]:
            image, info = scene()
            info.p[i] = value
            with self.assertRaises(ValueError):
                read_depth(image, info, CAMERA, 0.0)
        with self.assertRaises(ValueError):
            transform([0, 0, 0], [0, 0, 0, 0])

    def test_history_gaps_and_jump(self):
        tracker = Tracker()
        start = 1_800_000_000_000_000_000
        center = np.zeros(2)
        for i in [0, 1, 3, 4, 5, 6, 7]:
            stamp = start + i * STEP_NS
            ready, warm = tracker.step(stamp, center, [[0.1 * i, 0.0]])
            self.assertEqual(bool(warm), i < 7)
        np.testing.assert_allclose(ready["1"][:, 0], np.arange(8) * 0.1)
        with self.assertRaises(ValueError):
            tracker.step(stamp, center, [])
        self.assertEqual(tracker.step(stamp + STEP_NS, center, []), ({}, {}))
        for i, expected in [(2, "2"), (5, "3")]:
            ready, warm = tracker.step(stamp + i * STEP_NS, center, [[4.0, 0.0]])
            self.assertFalse(ready)
            self.assertEqual(list(warm), [expected])

    def test_limit_and_assignment(self):
        tracker = Tracker()
        points = [[i, 0] for i in reversed(range(15))]
        _, warm = tracker.step(STEP_NS, np.zeros(2), points)
        self.assertEqual([p[0] for p in warm.values()], list(range(12)))
        self.assertEqual(
            assign([[0, 0], [0.3, 0]], [[0.2, 0], [0.5, 0]], 0.25), [(0, 0), (1, 1)]
        )

    def make_node(self):
        # Exercise the subscriber callbacks with a controlled clock and TF buffer.
        node = SocialDepth.__new__(SocialDepth)
        node.reset_stream()
        node.last_now = 0
        node.rejected = 0
        node.dilate = True
        node.mode = "shadow"
        node.predict = MagicMock(backend="cpu")
        node.last_center = [0.0, 0.0]
        node.get_clock = MagicMock()
        node.get_logger = MagicMock()
        node.images = node.calibration = MagicMock()
        node.count_publishers = MagicMock(return_value=1)
        node.grid, node.mask, node.paths, node.slice, node.status = [
            MagicMock() for _ in range(5)
        ]
        node.tf = MagicMock()
        return node

    def test_camera_qos_changes(self):
        node = self.make_node()
        node.images.qos_profile.reliability = ReliabilityPolicy.BEST_EFFORT
        node.get_publishers_info_by_topic = MagicMock(return_value=[])
        node.destroy_subscription = MagicMock()
        node.create_subscription = MagicMock()
        node.match_image_qos()
        node.destroy_subscription.assert_not_called()
        camera = MagicMock()
        node.get_publishers_info_by_topic.return_value = [camera]
        node.receive_info(scene()[1])
        for policy in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT):
            camera.qos_profile.reliability = policy
            node.match_image_qos()
            qos = node.create_subscription.call_args.args[-1]
            self.assertEqual(qos.reliability, policy)
            self.assertIsNotNone(node.info)
            node.images.qos_profile = qos
            node.match_image_qos()
        self.assertEqual(node.destroy_subscription.call_count, 2)

    def test_stamp_and_publisher_guards(self):
        node = self.make_node()
        node.get_clock().now().nanoseconds = 3_000_000_000
        for stamp in [0, 2_749_999_999, 3_000_000_001]:
            node.receive(scene(stamp=stamp)[0])
        self.assertFalse(node.pending)
        msg, _ = scene(stamp=2_900_000_000)
        node.receive(msg)
        node.receive(msg)
        self.assertEqual(len(node.pending), 1)
        node.count_publishers.return_value = 2
        node.receive(scene(stamp=3_000_000_000)[0])
        self.assertFalse(node.pending)
        node.grid.publish.assert_not_called()

    def test_wait_expiry_and_clock_reset(self):
        node = self.make_node()
        msg, info = scene()
        node.receive_info(info)
        node.tf.lookup_transform.side_effect = TransformException("waiting")
        node.get_clock().now().nanoseconds = 1_010_000_000
        node.receive(msg)
        self.assertTrue(node.pending)
        node.get_clock().now().nanoseconds = 1_250_000_001
        node.process()
        self.assertFalse(node.pending)
        node.grid.publish.assert_not_called()
        node.get_clock().now().nanoseconds = 1_000_000_000
        node.process()
        self.assertIsNone(node.info)
        self.assertEqual(node.last_stamp, 0)

    def test_full_pipeline_with_lagging_tf(self):
        node = self.make_node()
        node.predict = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(node.predict.close)
        robot = TransformStamped()
        camera = TransformStamped()
        camera.transform.translation.z = 0.21
        q = camera.transform.rotation
        q.x, q.y, q.z, q.w = ROTATION

        def lookup(target, frame, when):
            self.assertEqual(target, "odom")
            if when.nanoseconds > node.get_clock().now().nanoseconds - 80_000_000:
                raise TransformException("waiting for odometry")
            return {"base_footprint": robot, OPTICAL: camera}[frame]

        node.tf.lookup_transform.side_effect = lookup
        for i in range(17):
            stamp = 1_000_000_000 + round(i * 1e9 / 15)
            msg, info = scene(y=i * 0.04 - 0.3, stamp=stamp)
            node.get_clock().now().nanoseconds = stamp
            node.receive_info(info)
            node.receive(msg)
        grid = node.grid.publish.call_args.args[0]
        self.assertEqual(grid.header.frame_id, "odom")
        self.assertEqual(grid.header.stamp.nanosec, round(14 * 1e9 / 15))
        self.assertEqual(len(grid.data), 13 * 120 * 120)
        self.assertEqual(max(grid.data), 100)
        state = json.loads(node.status.publish.call_args.args[0].data)
        (track,) = state["tracks"]
        self.assertFalse(track["held"])
        self.assertEqual(len(track["history"]), 8)
        self.assertEqual(len(track["nn"]), 12)
        self.assertGreater(track["nn"][-1][1], track["xy"][1])
        self.assertEqual(state["rejected"], 0)
        node.paths.publish.assert_called()

    def test_graph_and_stillness(self):
        h = np.tile([0.2, 0.4], (8, 1))
        v, lap = graph([h])
        self.assertEqual(v.shape, (1, 2, 8, 1))
        self.assertFalse(lap.any())
        paths, tracks = forecast(
            lambda batch: np.ones((1, 12, 2)), {"9": h}, {"3": np.zeros(2)}
        )
        self.assertTrue(tracks[0]["held"])
        self.assertEqual(len(paths), 2)
        for path in paths:
            self.assertFalse(np.diff(path, axis=0).any())

    def test_raster(self):
        path = np.column_stack((np.arange(13) * 0.1 + 0.025, np.full(13, 0.025)))
        origin, costs, mask = raster(np.zeros(2), [path])
        np.testing.assert_equal(origin, [-3, -3])
        self.assertEqual(costs.shape, (13, 120, 120))
        self.assertEqual(mask[0, 60, 60], 100)
        self.assertEqual(mask[12, 60, 60], 0)
        self.assertEqual(costs[12, 60, 84], 100)
        self.assertFalse(raster(np.zeros(2), [])[1].any())

    def test_demo_scenarios_use_real_model(self):
        predict = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(predict.close)
        for scenario in ("crossing", "turning", "standing"):
            tracker = Tracker()
            for step in range(20):
                ready, warm = tracker.step(1_000_000_000 + step * STEP_NS, np.zeros(2),
                                           observations(step * 0.1, scenario))
                paths, tracks = forecast(predict, ready, warm)
            self.assertTrue(tracks)
            self.assertFalse(warm)
            self.assertTrue(all(row["held"] == (scenario == "standing") for row in tracks))
            self.assertTrue(all(path.shape == (13, 2) for path in paths))
            self.assertTrue(all(np.isfinite(path).all() for path in paths))

    def test_markers_match_grid_paths_and_hold_policy(self):
        future = [[1.0 + i * 0.1, 0.0] for i in range(12)]
        row = {"id": "7", "xy": [0.9, 0.0], "history": [[0.8, 0.0], [0.9, 0.0]],
               "held": False, "nn": future}
        state = {"tracks": [row], "warming_tracks": [{"id": "8", "xy": [2, 0]}], "warming": 1}
        view = markers(Header(frame_id="odom"), state, 0.3)
        by_ns = {m.ns: m for m in view.markers}
        self.assertIn("warming_id", by_ns)
        self.assertIn("SHADOW", by_ns["dashboard"].text)
        for step in (3, 6, 9, 12):
            self.assertEqual(by_ns[f"mask_{step}"].pose.position.x, future[step - 1][0])
            self.assertEqual(by_ns[f"time_{step}"].text, f"+{step / 10:.1f}s")
        self.assertEqual(len(by_ns["forecast_samples"].points), 12)
        row["held"] = True
        held = {m.ns: m for m in markers(Header(frame_id="odom"), state, 0.3).markers}
        self.assertNotIn("forecast", held)
        self.assertNotIn("mask_12", held)
        self.assertIn("mask_0", held)

    def test_stale_view_drops_old_predictions_without_publishing_grid(self):
        node = self.make_node()
        node.get_clock().now().nanoseconds = 1_000_000_000
        node.get_clock().now().to_msg.return_value = Header().stamp
        node.report_waiting()
        view = node.paths.publish.call_args.args[0]
        self.assertTrue(any("WAITING" in m.text for m in view.markers))
        node.last_output_stamp = 750_000_000
        node.paths.publish.reset_mock()
        node.report_waiting()
        node.paths.publish.assert_not_called()
        node.get_clock().now().nanoseconds += 1
        node.report_waiting()
        view = node.paths.publish.call_args.args[0]
        self.assertTrue(any("STALE INPUT" in m.text for m in view.markers))
        self.assertFalse(any(m.ns == "forecast" for m in view.markers))
        node.grid.publish.assert_not_called()


if __name__ == "__main__":
    unittest.main()
