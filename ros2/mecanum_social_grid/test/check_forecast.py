"""Offline tests for the depth pipeline. No ROS graph or hardware required."""

import json
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
from geometry_msgs.msg import Point, TransformStamped
from dynamuhsim_perception_msgs.msg import HumanDetection, HumanDetectionArray
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tf2_ros import TransformException

PKG = Path(__file__).resolve().parents[1]
TEST_BACKEND = os.environ.get("DYNAMUHSIM_TEST_BACKEND", "cpu")
sys.path.insert(0, str(PKG / "scripts"))
from depth_geometry import read_depth, transform
from stgcnn_core import (
    DUAL, ETH, FULL52, SIGMA, STEP_NS, TRACK_SIGMA, DualPredictor, Predictor, forecast, graph, raster,
)
from stgcnn_node import SocialForecast, human_points
from tracking import Tracker, assign, recent_motion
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
        for i, expected in [(1, "2"), (7, "3")]:
            ready, warm = tracker.step(stamp + i * STEP_NS, center, [[4.0, 0.0]])
            self.assertEqual(list(ready), ["1"] if i == 1 else [])  # the lost person coasts
            self.assertEqual(list(warm), [expected])

    def test_missed_detections_coast_then_resume_same_id(self):
        tracker, center = Tracker(), np.zeros(2)
        def walk(i, seen=True):
            return tracker.step(10**9 + i * STEP_NS, center, [[3 - 0.1 * i, 0.2]] if seen else [])
        for i in range(12):
            walk(i)
        for i in range(12, 16):
            ready, warm = walk(i, seen=False)
            self.assertFalse(warm)
            self.assertEqual((list(ready), tracker.coasting), (["1"], 1))
            np.testing.assert_allclose(ready["1"][-1], [3 - 0.1 * i, 0.2], atol=0.05)
        self.assertEqual(len(tracker.tracks["1"].samples), 12)
        self.assertEqual((list(walk(16)[0]), tracker.coasting), (["1"], 0))
        for i in range(17, 22):
            walk(i, seen=False)
        self.assertEqual(walk(22, seen=False), ({}, {}))

    def test_coasting_needs_history_holds_still_people_and_respects_limit(self):
        tracker, center = Tracker(), np.zeros(2)
        tracker.step(10**9, center, [[2, 0]])
        self.assertEqual(tracker.step(10**9 + STEP_NS, center, []), ({}, {}))
        tracker = Tracker()
        people = [[i, 0] for i in range(12)]
        for i in range(8):
            noise = 0.01 * (-1) ** i
            tracker.step(10**9 + i * STEP_NS, center, [[x + noise, y] for x, y in people])
        ready, _ = tracker.step(10**9 + 11 * STEP_NS, center, [])
        np.testing.assert_allclose([h[-1] for h in ready.values()], people, atol=0.011)
        ready, warm = tracker.step(10**9 + 12 * STEP_NS, center, [[0, 3], [0, 4], [0, 5]])
        self.assertEqual((len(ready), len(warm), tracker.coasting), (9, 3, 9))
        self.assertLess(max(h[-1][0] for h in ready.values()), 8.1)

    def test_limit_and_assignment(self):
        tracker = Tracker()
        points = [[i, 0] for i in reversed(range(15))]
        _, warm = tracker.step(STEP_NS, np.zeros(2), points)
        self.assertEqual([p[0] for p in warm.values()], list(range(12)))
        self.assertEqual(
            assign([[0, 0], [0.3, 0]], [[0.2, 0], [0.5, 0]], 0.25), [(0, 0), (1, 1)]
        )

    def make_node(self, profile=FULL52):
        # Exercise the subscriber callbacks with a controlled clock and TF buffer.
        node = SocialForecast.__new__(SocialForecast)
        node.profile = profile
        node.planning = "grid"
        node.reset_stream()
        node.last_now = 0
        node.rejected = 0
        node.source = "depth"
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

    def rgbd(self, i=0):
        header = Header(frame_id="odom")
        header.stamp.sec, header.stamp.nanosec = divmod(10**9 + i * STEP_NS, 10**9)
        det = HumanDetection(class_id=0, class_name="person", confidence=0.8,
                             position_odom=Point(x=1.5, y=0.05 * i, z=0.8),
                             depth_m=1.5, valid_depth_samples=42, has_odom_pose=True)
        return HumanDetectionArray(header=header, camera_frame_id="camera_color_optical_frame",
                                   detections=[det], inference_time_ms=4.0, processing_time_ms=8.0)

    def test_only_valid_people_in_odom_are_tracked(self):
        msg = self.rgbd()
        msg.header.frame_id = "map"
        with self.assertRaises(ValueError):
            human_points(msg)
        for attr, value in [("class_id", 1), ("class_name", "chair"), ("confidence", float("nan")),
                            ("depth_m", 0.0), ("valid_depth_samples", 0),
                            ("has_odom_pose", False), ("position_odom", Point(x=float("nan")))]:
            msg = self.rgbd()
            setattr(msg.detections[0], attr, value)
            with self.assertRaises(ValueError):
                human_points(msg)
            msg.detections.append(self.rgbd().detections[0])
            self.assertEqual(human_points(msg), [(1.5, 0.0)])

    def test_rgbd_to_forecast_uses_only_base_tf_and_original_stamp(self):
        node = self.make_node()
        node.source = "yolo_rgbd"
        node.humans = MagicMock()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.mask.get_subscription_count.return_value = 0
        node.predict = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(node.predict.close)
        for i in range(9):
            msg = self.rgbd(i)
            node.get_clock().now().nanoseconds = 10**9 + i * STEP_NS + 45_000_000
            node.receive(msg)
        self.assertTrue(all(call.args[:2] == ("odom", "base_footprint")
                            for call in node.tf.lookup_transform.call_args_list))
        grid = node.grid.publish.call_args.args[0]
        self.assertEqual(grid.header, msg.header)
        self.assertEqual(max(grid.data), 100)
        node.mask.publish.assert_not_called()
        state = json.loads(node.status.publish.call_args.args[0].data)
        self.assertEqual(state["source"], "yolo_rgbd")
        self.assertEqual(state["age_ms"], 45.0)
        self.assertEqual(state["sensors"]["yolo_rgbd"]["inference_ms"], 4.0)
        track, = state["tracks"]
        self.assertFalse(track["held"])
        self.assertEqual(track["id"], "1")
        self.assertEqual(len(track["nn"]), 12)
        self.assertGreater(track["nn"][-1][1], track["xy"][1])
        self.assertIn("YOLO", node.paths.publish.call_args.args[0].markers[1].text)
        empty = self.rgbd(9)
        empty.detections = []
        node.get_clock().now().nanoseconds += STEP_NS
        node.receive(empty)
        state = json.loads(node.status.publish.call_args.args[0].data)
        self.assertEqual((state["coasting"], state["dropped"], len(state["tracks"])), (1, 0, 1))
        empty = self.rgbd(15)
        empty.detections = []
        node.get_clock().now().nanoseconds += 6 * STEP_NS
        node.receive(empty)
        self.assertFalse(any(node.grid.publish.call_args.args[0].data))
        self.assertEqual(json.loads(node.status.publish.call_args.args[0].data)["tracks"], [])

    def test_predictive_grid_with_turn_and_warming_track(self):
        node = self.make_node()
        node.source, node.mode, node.planning = "yolo_rgbd", "mppi", "predictive"
        node.humans = MagicMock()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.predict = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(node.predict.close)
        for i in range(8):
            node.get_clock().now().nanoseconds = 10**9 + i*STEP_NS + 50_000_000
            msg = self.rgbd(i)
            p = msg.detections[0].position_odom
            p.x, p.y = 1.2 + min(i-3, 0)*.05, -1.5 + max(i-3, 0)*.05
            if i == 7:
                msg.detections.append(self.rgbd(i).detections[0])
            node.receive(msg)
            grid = node.grid.publish.call_args.args[0]
            self.assertEqual(len(grid.forecasts), int(i == 7))
        f, = grid.forecasts
        self.assertTrue(f.turning)
        self.assertEqual(f.id, 1)
        np.testing.assert_allclose([f.x[0], f.y[0], f.vx, f.vy], [1.2, -1.3, 0., .5], atol=1e-5)
        state = json.loads(node.status.publish.call_args.args[0].data)
        np.testing.assert_allclose(np.array([f.x, f.y]).T[1:], state["tracks"][0]["nn"])
        self.assertEqual(state["warming"], 1)
        self.assertIn("behavior", {m.ns for m in node.paths.publish.call_args.args[0].markers})
        velocity, _ = recent_motion(np.ones((8, 2)))
        np.testing.assert_equal(velocity, [0., 0.])

    def test_eth_rgbd_history_grid_and_markers(self):
        node = self.make_node(ETH)
        node.source = "yolo_rgbd"
        node.humans = MagicMock()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.predict = Predictor(PKG / "model" / ETH.filename, backend=TEST_BACKEND)
        self.addCleanup(node.predict.close)
        for i in range(29):
            node.get_clock().now().nanoseconds = 10**9 + i * STEP_NS + 45_000_000
            node.receive(self.rgbd(i))
            state = json.loads(node.status.publish.call_args.args[0].data)
            self.assertEqual(state["warming"], int(i < 28))
        self.assertEqual((state["social_profile"], state["history_s"], state["horizon_s"]),
                         ("eth", 2.8, 4.8))
        row, = state["tracks"]
        np.testing.assert_allclose(np.array(row["history"])[:, 1], np.arange(8) * .2, atol=1e-6)
        self.assertEqual(len(row["nn"]), 12)
        grid = node.grid.publish.call_args.args[0]
        self.assertEqual(grid.step_ns, 400_000_000)
        self.assertEqual(node.mask.publish.call_args.args[0].step_ns, grid.step_ns)
        planes = np.array(grid.data).reshape(13, 120, 120)
        expected = np.rint((planes[1].astype(float) + planes[2]) / 2)
        np.testing.assert_array_equal(node.slice.publish.call_args.args[0].data, expected.ravel())
        labels = {m.ns: m.text for m in node.paths.publish.call_args.args[0].markers}
        self.assertEqual(labels["time_12"], "+4.8s")
        self.assertIn("2.8 s", labels["dashboard"])
        # Network spacing must not extend the 500 ms limit on missing observations.
        node.get_clock().now().nanoseconds += 6 * STEP_NS
        node.receive(self.rgbd(34))
        state = json.loads(node.status.publish.call_args.args[0].data)
        self.assertEqual(state["warming"], 1)
        self.assertEqual(state["tracks"], [])

    def test_dual_joins_both_checkpoints_with_uncertainty(self):
        node = self.make_node(DUAL)
        node.source, node.mode, node.planning = "yolo_rgbd", "mppi", "predictive"
        node.humans = MagicMock()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.predict = DualPredictor(PKG / "model", TEST_BACKEND)
        self.addCleanup(node.predict.close)
        for i in range(12):
            node.get_clock().now().nanoseconds = 10**9 + i * STEP_NS + 45_000_000
            node.receive(self.rgbd(i))
        grid = node.grid.publish.call_args.args[0]
        self.assertEqual(grid.step_ns, 200_000_000)
        person, = grid.forecasts  # 0.7 s of history is enough, ETH alone would still be waiting
        mean = np.array([person.mean_x, person.mean_y]).T
        self.assertEqual(mean.shape, (49, 2))
        # Same Full52 path as before for 1.2 s, then a continuous path to 4.8 s.
        full = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(full.close)
        history = np.array(json.loads(node.status.publish.call_args.args[0].data)["tracks"][0]["history"])
        np.testing.assert_allclose(mean[1:13], full(history[None])[0], atol=1e-4)
        self.assertLess(np.linalg.norm(np.diff(mean, axis=0), axis=1).max(), 0.15)
        xx, xy, yy = np.array(person.cov_xx), np.array(person.cov_xy), np.array(person.cov_yy)
        self.assertTrue((xx * yy > xy**2).all() and (np.diff(xx + yy) > 0).all())
        self.assertAlmostEqual(xx[0], TRACK_SIGMA**2, places=6)
        # A likely but uncertain place costs less than the person's present position.
        planes = np.array(grid.data).reshape(13, 120, 120)
        self.assertGreater(planes[0].max(), 95)
        self.assertLess(planes[12].max(), planes[4].max())
        labels = {m.ns: m.text for m in node.paths.publish.call_args.args[0].markers}
        self.assertIn("5 channels", labels["dashboard"])
        self.assertIn("intention", labels)

    def test_spread_raster_matches_fixed_width_without_uncertainty(self):
        path = np.column_stack([np.linspace(0, 1, 13), np.zeros(13)])
        _, plain, mask = raster(np.zeros(2), [path])
        _, spread, same = raster(np.zeros(2), [path], np.zeros((1, 13, 2, 2)))
        self.assertLessEqual(np.abs(plain.astype(int) - spread).max(), 1)
        np.testing.assert_array_equal(mask, same)
        wide = np.tile(np.diag([1.0, 0.01]), (1, 13, 1, 1))
        predict = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(predict.close)
        for backend in (raster, predict.raster):
            _, costs, _ = backend(np.zeros(2), [path], wide)
            along, across = costs[0, 60, 80], costs[0, 80, 60]
            self.assertGreater(along, 3 * max(1, across))
            self.assertLess(costs.max(), 100 * SIGMA / 1.0)
            with self.assertRaises(ValueError):
                backend(np.zeros(2), [path], -wide)

    def test_eth_metric_graph_and_reference_output(self):
        predict = Predictor(PKG / "model" / ETH.filename, backend=TEST_BACKEND)
        self.addCleanup(predict.close)
        h = np.arange(32).reshape(2, 8, 2) * .04
        v, _ = graph(h, predict.profile.units_per_metre)
        np.testing.assert_allclose(v[:, :, 1:], .08, atol=1e-6)
        np.testing.assert_allclose(predict(h)[:, -1],
                                   [[1.6611633, 1.0943942], [2.7521498, 1.7971512]], atol=2e-4)

    def test_rgbd_rejects_missing_pose_stale_duplicate_and_multiple_publishers(self):
        node = self.make_node()
        node.source = "yolo_rgbd"
        node.humans = MagicMock()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.get_clock().now().nanoseconds = 1_400_000_000
        node.receive(self.rgbd(0))
        invalid = self.rgbd(2)
        invalid.detections[0].has_odom_pose = False
        node.receive(invalid)
        node.receive(self.rgbd(2))
        node.count_publishers.return_value = 2
        node.receive(self.rgbd(3))
        self.assertEqual(node.rejected, 4)
        node.grid.publish.assert_not_called()
        node.predict.assert_not_called()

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

    def test_grid_backend_matches_cpu_costs_and_exact_occupancy(self):
        predict = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(predict.close)
        rng = np.random.default_rng(42)
        center = np.array([1.23, -0.4])
        # Exercise dynamic track counts, clipping and exact cell/radius boundaries.
        edge = np.tile([1.225, -0.375], (13, 1))
        for n in (0, 1, 4, 12, 2):
            for _ in range(5):
                paths = [rng.uniform(-4, 4, size=(13, 2)) + center for _ in range(n)]
                if n:
                    paths[-1] = edge
                origin, costs, mask = raster(center, paths)
                actual_origin, actual_costs, actual_mask = predict.raster(center, paths)
                np.testing.assert_array_equal(origin, actual_origin)
                np.testing.assert_array_equal(mask, actual_mask)
                # expf and NumPy exp may round to opposite sides of half a cost unit.
                self.assertLessEqual(int(np.abs(costs.astype(np.int16) - actual_costs).max()), 1)
                _, plain, no_mask = predict.raster(center, paths, with_mask=False)
                np.testing.assert_array_equal(plain, actual_costs)
                self.assertIsNone(no_mask)
        for invalid in (np.zeros((12, 2)), np.full((13, 2), np.nan)):
            with self.assertRaises(ValueError):
                predict.raster(center, [invalid])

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
