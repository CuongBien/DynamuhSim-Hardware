"""Offline tests for the depth pipeline. No ROS graph or hardware required."""

import dataclasses
import json
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import yaml
from geometry_msgs.msg import Point, TransformStamped
from dynamuhsim_perception_msgs.msg import FusedObject, FusedObjectArray, HumanDetection, HumanDetectionArray
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Header
from tf2_ros import TransformException

PKG = Path(__file__).resolve().parents[1]
TEST_BACKEND = os.environ.get("DYNAMUHSIM_TEST_BACKEND", "cpu")
sys.path.insert(0, str(PKG / "scripts"))
from depth_geometry import read_depth, transform
import stgcnn_core
import stgcnn_node
from stgcnn_core import (
    DUAL, ETH, FULL52, SIGMA, STEP_NS, TRACK_SIGMA, DualPredictor, Predictor, forecast, graph, raster,
)
from stgcnn_node import SocialForecast, fused_points, human_points
import tracking
from tracking import Tracker, assign, recent_motion
from markers import markers
from demo_node import observations
import social_check
from mecanum_social_grid.msg import TimedGrid

# (ms, id, y, coasting) of forecast people: see test_fused_legacy_switch_reproduces_1678a65.
GOLDEN_1678A65 = [(700, '1', 0.35, 0), (800, '1', 0.4, 0), (900, '1', 0.45, 0), (1000, '1', 0.5, 0), (1100, '1', 0.55, 0),
                  (1200, '1', 0.6, 0), (1300, '1', 0.65, 0), (1400, '1', 0.7, 0), (1500, '1', 0.75, 0), (1600, '1', 0.8, 0),
                  (1700, '1', 0.85, 0), (1800, '1', 0.9, 0), (1900, '1', 0.95, 0), (2000, '1', 1.0, 0), (2100, '1', 1.05, 0),
                  (2200, '1', 1.1, 0), (2300, '1', 1.15, 1), (2400, '1', 1.2, 1), (2500, '1', 1.25, 1), (2600, '1', 1.3, 1),
                  (2700, '1', 1.35, 1)]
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
        node.source = "depth"
        node.fused_ids = node.warm_start = True
        node.warm_start_std = 0.35
        node.lidar_movers = False
        node.memory_s = 0.0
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
        # RGB-D has no velocity, so a new person still waits for 0.7 s of history.
        self.check_turn_and_warming_track("yolo_rgbd", lambda i: int(i == 7))
        # Fusion velocity forecasts the first person from the first message and the second on arrival.
        self.check_turn_and_warming_track("fused", lambda i: 1 + int(i == 7))

    def check_turn_and_warming_track(self, source, expected):
        node = self.make_node()
        node.source, node.mode, node.planning = source, "mppi", "predictive"
        node.reset_stream()
        node.humans = MagicMock()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.predict = Predictor(PKG / "model/stgcnn.onnx", backend=TEST_BACKEND)
        self.addCleanup(node.predict.close)
        for i in range(8):
            node.get_clock().now().nanoseconds = 10**9 + i*STEP_NS + 50_000_000
            x, y = 1.2 + min(i-3, 0)*.05, -1.5 + max(i-3, 0)*.05
            if source == "yolo_rgbd":
                msg = self.rgbd(i)
                p = msg.detections[0].position_odom
                p.x, p.y = x, y
                if i == 7:
                    msg.detections.append(self.rgbd(i).detections[0])
                node.receive(msg)
            else:
                walk = (x, y, .5 * (i > 3), 0, -1)
                self.send_fused(node, i * 100, [walk, (1.5, .35, .5, 0, -1)][:1 + (i == 7)],
                                std=.3, vx=.5 * (i <= 3))
            grid = node.grid.publish.call_args.args[0]
            self.assertEqual(len(grid.forecasts), expected(i))
        f = grid.forecasts[0]
        self.assertTrue(f.turning)
        self.assertEqual(f.id, 1)
        np.testing.assert_allclose([f.x[0], f.y[0], f.vx, f.vy], [1.2, -1.3, 0., .5], atol=1e-5)
        state = json.loads(node.status.publish.call_args.args[0].data)
        np.testing.assert_allclose(np.array([f.x, f.y]).T[1:], state["tracks"][0]["nn"])
        self.assertEqual(state["warming"], 1)
        self.assertIn("behavior", {m.ns for m in node.paths.publish.call_args.args[0].markers})
        velocity, _ = recent_motion(np.ones((8, 2)))
        np.testing.assert_equal(velocity, [0., 0.])

    def fused_node(self, fused_ids=True):
        node = self.make_node()
        node.source, node.humans, node.fused_ids = "fused", MagicMock(), fused_ids
        node.reset_stream()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.predict.side_effect = lambda h: np.repeat(h[:, -1:], 12, axis=1)
        node.predict.raster.side_effect = raster
        return node

    def send_fused(self, node, ms, people, ids=None, must_publish=True, std=0.0, vx=0.0):
        """Each person is (x, y, vy, LiDAR age in s, camera age in s), as published by the fusion node."""
        msg = FusedObjectArray(header=Header(frame_id="odom"))
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(10**9 + ms * 10**6, 10**9)
        for i, (x, y, vy, lidar, camera) in enumerate(people):
            row = FusedObject(id=ids[i] if ids else i + 1, class_id=FusedObject.CLASS_PERSON, semantic_confidence=0.9,
                              tracking_state=FusedObject.TRACKING_CONFIRMED,
                              lidar_age_s=float(lidar), camera_age_s=float(camera))
            row.position.x, row.position.y, row.velocity.y = float(x), float(y), float(vy)
            row.velocity.x = float(vx)
            row.covariance[10] = row.covariance[15] = std ** 2  # 0: the fusion gave no uncertainty
            for age, when in ((lidar, row.last_lidar_stamp), (camera, row.last_camera_stamp)):
                if age >= 0:  # the fusion keeps stamps as double seconds, so they come back 200 ns off
                    when.sec, when.nanosec = divmod(10**9 + ms * 10**6 - round(age * 1e9) + 200 * (age > 0), 10**9)
            msg.objects.append(row)
        node.get_clock().now().nanoseconds = 10**9 + (ms + 50) * 10**6
        node.grid.publish.reset_mock()
        node.receive(msg)
        if must_publish:
            node.grid.publish.assert_called_once()
        return json.loads(node.status.publish.call_args.args[0].data)

    def test_fused_prediction_expires_from_the_last_real_measurement(self):
        node = self.fused_node()
        shown = []
        for ms in range(0, 3000, 100):
            # Measured until 1.0 s, predicted by the fusion until 2.2 s, then removed.
            age = max(0, ms - 1000) / 1000
            people = [(2, 0.5 * ms / 1000, 0.5, age, -1)] if ms <= 2200 else []
            state = self.send_fused(node, ms, people)
            if state["tracks"] or state["warming_tracks"]:
                shown.append(ms)
        self.assertEqual(shown, list(range(0, 1600, 100)))

    def test_fused_prediction_never_enters_the_observed_history(self):
        node = self.fused_node()
        for ms in range(0, 1100, 100):
            self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, 0, -1)])
        # Hidden while turning back: the fusion keeps walking the old way for 0.3 s.
        ages = []
        for ms in (1100, 1200, 1300):
            state = self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, (ms - 1000) / 1000, -1)])
            ages.append(state.get("measurement_age_ms"))
            np.testing.assert_allclose(state["tracks"][0]["xy"], [2, 0.5 * ms / 1000], atol=1e-6)
        state = self.send_fused(node, 1400, [(2, 0.4, -0.5, 0, -1)])
        self.assertEqual([t["id"] for t in state["tracks"]], ["1"])
        stamps, xy = zip(*node.tracker.samples["1"])
        self.assertEqual([(t - 10**9) // 10**6 for t in stamps], [*range(0, 1100, 100), 1400])
        self.assertLessEqual(max(p[1] for p in xy), 0.5 + 1e-6)
        self.assertEqual(ages, [{"1": 100}, {"1": 200}, {"1": 300}])

    def test_fused_measurement_is_stored_once_at_its_own_time(self):
        node = self.fused_node()
        for ms in range(0, 900, 100):
            self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, 0, 0.02)])
        # The camera frame at 870 ms only reaches the forecast through later messages.
        for ms in (900, 960):
            state = self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, ms / 1000 - 0.8, (ms - 870) / 1000)])
            self.assertEqual((len(state["tracks"]), state["coasting"], state["dropped"]), (1, 0, 0))
        samples = [(t, p) for t, p in node.tracker.samples["1"] if t > 1_800_000_000]
        self.assertEqual(len(samples), 1)
        self.assertAlmostEqual(samples[0][0] / 1e6, 1870, delta=0.01)
        np.testing.assert_allclose(samples[0][1], [2, 0.435], atol=1e-6)

    def test_fused_people_stay_on_the_grid_between_sensor_frames(self):
        node = self.fused_node()
        state = self.send_fused(node, 0, [(2, 0, 0, 0, -1), (2, 2, 0, 0, -1)])
        self.assertEqual(state["warming"], 2)
        # Only the second person is measured in this frame. Neither may vanish.
        state = self.send_fused(node, 60, [(2, 0, 0, 0.06, -1), (2, 2, 0, 0.06, 0)])
        self.assertEqual((state["warming"], state["dropped"]), (2, 0))
        # The limit belongs to the measurement: 500 ms is kept, anything older is not.
        for age, count in ((0.5, 1), (0.501, 0), (float("nan"), 0), (-1, 0)):
            node = self.fused_node()
            state = self.send_fused(node, 0, [(2, 0, 0, age, -1)])
            self.assertEqual(state["warming"], count, age)

    def test_fused_forecast_ends_when_the_fusion_drops_the_person(self):
        for dropped in (1100, 1300, 2200):  # last message that still contains the person
            node = self.fused_node()
            shown = []
            for ms in range(0, 3000, 100):
                age = max(0, ms - 1000) / 1000
                state = self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, age, -1)] if ms <= dropped else [])
                self.assertEqual(state["coasting"], 0)
                if state["tracks"] or state["warming_tracks"]:
                    shown.append(ms)
            self.assertLessEqual(shown[-1], dropped)
            self.assertEqual(shown[-1], min(dropped, 1500))  # nor beyond 0.5 s without a measurement

    def test_fused_ids_survive_people_meeting(self):
        rng = np.random.default_rng(3)
        for turn_back in (True, False):
            node = self.fused_node()
            for k in range(40):
                s = k * 0.1 - 2
                truth = {41: (2.0, -abs(s) - 0.05 if turn_back else s), 7: (2.1, abs(s) + 0.05 if turn_back else -s)}
                ids = [41, 7] if k % 2 else [7, 41]  # the order in the message carries no identity
                noisy = {i: np.add(p, rng.normal(0, 0.03, 2)) for i, p in truth.items()}
                state = self.send_fused(node, k * 100, [(*noisy[i], 0, 0, -1) for i in ids], ids)
                rows = {r["id"]: r["xy"] for r in state["tracks"] + state["warming_tracks"]}
                self.assertEqual(set(rows), {"41", "7"})
                for i in ids:
                    np.testing.assert_allclose(rows[str(i)], noisy[i], atol=1e-6)
            for i, side in ((41, 0), (7, 0.1)):  # whole histories stay with their owner
                own = np.array([p for _, p in node.tracker.samples[str(i)]])
                self.assertLess(np.abs(own[:, 0] - 2 - side).mean(), 0.05)
                self.assertEqual(len(own), 40)

    def test_fused_interleaved_sensors_store_every_measurement_once(self):
        node = self.fused_node()
        # LiDAR every 100 ms, camera every 66 ms. A message carries the newest stamp of each sensor.
        for ms in sorted({*range(0, 2000, 100), *range(10, 2000, 66)}):
            lidar, camera = ms // 100 * 100, (ms - 10) // 66 * 66 + 10
            self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, (ms - lidar) / 1000,
                                        (ms - camera) / 1000 if camera >= 0 else -1)], must_publish=False)
        stamps, xy = zip(*node.tracker.samples["1"])
        ms = (np.array(stamps) - 10**9) / 1e6
        real = np.array(sorted({*range(0, 2000, 100), *range(10, 2000, 66)}))
        self.assertGreater(np.diff(ms).min(), 1)
        self.assertLess(max(np.abs(real - m).min() for m in ms), 0.001)
        np.testing.assert_allclose(np.array(xy)[:, 1], 0.5 * ms / 1000, atol=1e-5)

    def test_fused_id_returning_after_the_limit_starts_a_new_history(self):
        node = self.fused_node()
        for ms in range(0, 1100, 100):
            self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, 0, -1)])
        for ms in range(1100, 1800, 100):
            self.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, (ms - 1000) / 1000, -1)])
        state = self.send_fused(node, 1800, [(2, 0.4, -0.5, 0, -1)])
        self.assertEqual(([r["id"] for r in state["warming_tracks"]], state["tracks"]), (["1"], []))

    def predictive_node(self, **options):
        node = self.fused_node()
        node.mode, node.planning = "mppi", "predictive"
        for key, value in options.items():
            setattr(node, key, value)
        return node

    def sent(self, node):
        grid = node.grid.publish.call_args.args[0]
        return grid.forecasts, np.array(grid.data).reshape(13, 120, 120), (grid.origin_x, grid.origin_y)

    def cost_at(self, node, k, x, y):
        _, planes, (ox, oy) = self.sent(node)
        return planes[k, int((y - oy) / 0.05), int((x - ox) / 0.05)]

    def test_new_walking_person_is_forecast_by_velocity_until_the_model_takes_over(self):
        node = self.predictive_node()
        for ms in range(0, 900, 100):
            y = -1 + 0.8 * ms / 1000
            state = self.send_fused(node, ms, [(2.01, y, 0.8, 0, -1)], [9], std=0.35)
            (f,), _, _ = self.sent(node)
            self.assertEqual((f.id, f.turning), (9, False))
            self.assertAlmostEqual(f.vy, 0.8, places=3)
            if ms < 700:
                np.testing.assert_allclose(f.y, y + 0.08 * np.arange(13), atol=1e-6)
                np.testing.assert_allclose(f.x, 2.01, atol=1e-6)
                self.assertGreater(self.cost_at(node, 12, 2.01, y + 0.96), 95)
                self.assertLess(self.cost_at(node, 12, 2.01, y), 15)
                (row,), tracks = state["warming_tracks"], state["tracks"]
                self.assertEqual((row["forecast_source"], len(row["path"]), tracks), ("velocity", 12, []))
            else:
                (row,), warming = state["tracks"], state["warming_tracks"]
                self.assertEqual((row["forecast_source"], warming), ("model", []))
        names = {m.ns for m in node.paths.publish.call_args_list[0].args[0].markers}
        self.assertTrue({"warming_forecast", "recent_velocity"} <= names)

    def test_new_standing_person_is_held_and_sent_to_the_planner(self):
        # 0.25 m/s cannot be told from zero when its own deviation is 0.30 m/s.
        for vy, std in ((0.05, 0.05), (0.25, 0.30), (0.0, 0.35)):
            node = self.predictive_node()
            state = self.send_fused(node, 0, [(2.01, 0.01, vy, 0, -1)], std=std)
            (f,), _, _ = self.sent(node)
            self.assertEqual((f.vx, f.vy), (0, 0))
            np.testing.assert_allclose([f.x, f.y], [[2.01] * 13, [0.01] * 13], atol=1e-6)
            self.assertEqual(state["warming_tracks"][0]["forecast_source"], "velocity")
            self.assertGreater(self.cost_at(node, 12, 2.01, 0.01), 95)

    def test_new_person_with_unreliable_velocity_stays_on_the_grid_only(self):
        nan, inf = float("nan"), float("inf")
        for vy, std in ((0.8, 0.36), (0.8, 1.2), (0.8, 0.0), (nan, 0.1), (inf, 0.1),
                        (0.8, nan), (0.8, inf), (3.1, 0.1)):
            node = self.predictive_node()
            for ms, age in ((0, 0), (60, 0.06)):  # the second message must not spread NaN into history
                state = self.send_fused(node, ms, [(2.01, 0.01, vy, age, -1)], std=std)
                self.assertEqual(len(self.sent(node)[0]), 0, (vy, std))
                self.assertGreater(self.cost_at(node, 12, 2.01, 0.01), 95)
                row, = state["warming_tracks"]
                self.assertEqual(row["forecast_source"], "hold")
            self.assertTrue(all(np.isfinite(p).all() for _, p in node.tracker.samples["1"]))

    def test_more_than_twelve_people_keep_the_nearest_in_grid_and_message(self):
        node = self.predictive_node()
        old = [(0.5 + 0.15 * i, 1, 0.5, 0, -1) for i in range(6)]
        for ms in range(0, 800, 100):
            crowd = [(x, y + 0.5 * ms / 1000, *rest) for x, y, *rest in old]
            if ms == 700:  # nine more people arrive at once, two of them farthest away
                crowd += [(0.5 + 0.1 * i, -1, 0.5, 0, -1) for i in range(7)] + [(2.8, 2.5, 0.5, 0, -1)] * 2
            state = self.send_fused(node, ms, crowd, std=0.2)
        forecasts, _, _ = self.sent(node)
        self.assertEqual((len(forecasts), len(state["tracks"]), state["warming"], state["dropped"]), (12, 5, 7, 3))
        self.assertEqual(len({f.id for f in forecasts}), 12)
        self.assertFalse({14, 15} & {f.id for f in forecasts})
        for f in forecasts:  # every path belongs to its own ID
            np.testing.assert_allclose([f.x[0], f.y[0]], crowd[f.id - 1][:2], atol=1e-6)

    def test_warm_start_switch_and_threshold(self):
        for options, count in (({}, 1), ({"warm_start": False}, 0), ({"warm_start_std": 0.2}, 0)):
            node = self.predictive_node(**options)
            state = self.send_fused(node, 0, [(2.01, 0.01, 0.8, 0, -1)], std=0.3)
            self.assertEqual(len(self.sent(node)[0]), count)
            self.assertEqual(state["warming_tracks"][0]["forecast_source"], "velocity" if count else "hold")
            self.assertEqual(self.cost_at(node, 12, 2.01, 0.01) > 95, not count)
        # E0 has no fusion velocity to use, whatever the warm start switch says.
        node = self.fused_node(fused_ids=False)
        node.mode, node.planning = "mppi", "predictive"
        self.send_fused(node, 0, [(2.01, 0.01, 0.8, 0, -1)], std=0.1)
        self.assertEqual(len(self.sent(node)[0]), 0)

    def test_fused_legacy_switch_reproduces_1678a65(self):
        node = self.fused_node(fused_ids=False)
        rows = []
        for ms in range(0, 3000, 100):
            age = max(0, ms - 1000) / 1000
            people = [(2, 0.5 * ms / 1000, 0.5, age, -1)] if ms <= 2200 else []
            state = self.send_fused(node, ms, people, [55])
            rows += [(ms, r["id"], round(r["xy"][1], 3), state["coasting"]) for r in state["tracks"]]
        # Recorded from commit 1678a65 with these messages.
        self.assertEqual(rows, GOLDEN_1678A65)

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
        self.assertEqual(labels["intention_time"], "+4.8s")
        # The website reads this one line: it must reach the end of the forecast, like RViz.
        line, = [m for m in node.paths.publish.call_args.args[0].markers if m.ns == "forecast"]
        np.testing.assert_allclose([line.points[-1].x, line.points[-1].y], mean[48], atol=1e-6)
        self.assertEqual(len(line.points), len(line.colors))
        self.assertLessEqual(len(line.points), 64)

    def test_lidar_only_walkers_count_outside_the_camera_view_only(self):
        from movers import Movers
        for y, count in ((0.0, 0), (2.0, 1)):
            node = self.dual_node()
            node.movers, node.scan_queue = Movers(), []
            obj = FusedObject(id=5, class_id=0, tracking_state=1, motion_state=2, radius=0.25, lidar_hits=12)
            obj.position.x, obj.position.y, obj.velocity.x = 2.0 - y, y, 0.8
            msg, still = FusedObjectArray(objects=[obj]), TransformStamped().transform
            still.rotation.w = 1.0
            self.assertEqual(len(node.walkers(10**9, msg, still)), count)

    def scan(self, ms, wall):
        """Free all around, or with a wall 1 m ahead of the robot."""
        scan = LaserScan(header=Header(frame_id="laser"), angle_min=-np.pi, angle_increment=np.pi / 360)
        scan.header.stamp.sec, scan.header.stamp.nanosec = 1 + ms // 1000, ms % 1000 * 10**6
        angles = scan.angle_min + np.arange(720) * scan.angle_increment
        scan.ranges = np.where(wall & (np.abs(angles) < 0.9), 1.0, np.inf).tolist()
        return scan

    def test_people_out_of_sight_stay_in_the_message(self):
        """The whole node, both kinds of forecast: hidden for 1.5 s behind a wall, back under another ID of the fusion."""
        for joint in (False, True):
            with self.subTest(joint=joint):
                node = self.dual_node(memory_s=2.5)
                node.tf.lookup_transform.return_value.transform.rotation.w = 1.0
                if joint:
                    node.predict = stgcnn_core.JointPredictor(PKG / "model", TEST_BACKEND)
                    self.addCleanup(node.predict.close)
                place = lambda ms: -1 + 0.8 * ms / 1000  # noqa: E731

                def step(ms, people, wall):
                    node.receive_scan(self.scan(ms, wall))
                    state = self.send_fused(node, ms, people, ids=[1 if ms < 1200 else 7])
                    return state, node.grid.publish.call_args.args[0]
                for ms in range(0, 1200, 100):
                    state, _ = step(ms, [(2.0, place(ms), 0.8, 0, -1)], False)
                    self.assertEqual(state["unseen"], [])
                for ms in range(1200, 2700, 100):
                    state, grid = step(ms, [], True)
                    person, = grid.forecasts  # nobody disappears from the planner
                    if ms >= 1700:
                        self.assertEqual((state["tracks"], [row["id"] for row in state["unseen"]]), ([], ["1"]))
                        self.assertEqual((len(person.mean_x), len(person.scenario_x)), (49, 260 if joint else 0))
                        np.testing.assert_allclose([person.mean_x[0], person.mean_y[0]], [2, place(ms)], atol=0.35)
                        self.assertGreater(max(grid.data), 20)
                self.assertGreater(person.cov_xx[0], 0.02)  # less certain than somebody seen
                stamps = [m for m in node.paths.publish.call_args.args[0].markers if "out of sight" in m.text]
                self.assertEqual(len(stamps), 1)
                state, grid = step(2700, [(2.0, place(2700), 0.8, 0, -1)], False)
                self.assertEqual((state["unseen"], [f.id for f in grid.forecasts]), ([], [1]))
                self.assertEqual(state["tracks"][0]["forecast_source"], "model")
                # Gone for good: the LiDAR looks through the place, and they do not stay for 2.5 s.
                left = [bool(step(ms, [], False)[1].forecasts) for ms in range(2800, 4000, 100)]
                self.assertLessEqual(sum(left), 6)

    def test_memory_needs_a_forecast_that_reaches_far_enough(self):
        node = self.dual_node()
        self.assertIsNone(node.memory)
        for ms in (*range(0, 900, 100), 1500):
            self.send_fused(node, ms, [(2, ms / 1000, 0, 0, -1)] if ms < 900 else [])
        self.assertEqual(len(node.grid.publish.call_args.args[0].forecasts), 0)  # off: as before

    def test_near_far_keeps_the_near_forecast_and_is_less_certain_far_ahead(self):
        near_far, dual = (DualPredictor(PKG / "model", TEST_BACKEND, profile=p) for p in (stgcnn_core.NEAR_FAR, DUAL))
        for predict in (near_far, dual):
            self.addCleanup(predict.close)
        t = np.arange(-28, 1)[:, None] * 0.1
        fine = (t * [0.9, 0.2] + [2, 1])[None]
        a, b = (predict(fine[:, -8:], fine[:, ::4], [[0.9, 0.2]], [False]) for predict in (near_far, dual))
        np.testing.assert_allclose(a[0][:, :13], b[0][:, :13], atol=1e-5)  # 1.2 s, both Full52
        self.assertLess(np.linalg.norm(np.diff(a[0], axis=1), axis=-1).max(), 0.2)  # no jump where the far network starts
        size = np.linalg.eigvalsh(a[1][0])
        self.assertTrue((size > 0).all())
        self.assertGreater(size[48, 1], size[24, 1])
        self.assertGreater(size[12, 1], np.linalg.eigvalsh(b[1][0])[12, 1])

    def test_jmid_draws_the_future_of_the_whole_group(self):
        predict, dual = stgcnn_core.JointPredictor(PKG / "model", TEST_BACKEND), DualPredictor(PKG / "model", TEST_BACKEND)
        for p in (predict, dual):
            self.addCleanup(p.close)
        t = np.arange(-28, 1)[:, None] * 0.1
        walk = np.stack([t * [0.9, 0.2] + [2, 1], t * [-0.8, 0.0] + [4, 1.5], 0 * t + [1, -2]])  # the third stands still
        call = walk[:, -8:], walk[:, ::4], [[0.9, 0.2], [-0.8, 0], [0, 0]], [False] * 3
        mean, cov, held = predict(*call, keys=["3", "8", "5"])
        s = predict.scenarios.copy()
        self.assertEqual((mean.shape, cov.shape, s.shape, held.tolist()),
                         ((3, 49, 2), (3, 49, 2, 2), (stgcnn_core.SCENARIOS, 3, 13, 2), [False, False, True]))
        np.testing.assert_allclose(s[:, :, 0], np.broadcast_to(walk[:, -1], (stgcnn_core.SCENARIOS, 3, 2)), atol=1e-6)
        np.testing.assert_allclose(s.mean(0), mean[:, ::4], atol=1e-6)  # what MPPI reads is what the grid shows
        # Two very different networks agree on the next 1.2 s of people who walk straight on.
        np.testing.assert_allclose(mean[:, 12], dual(*call)[0][:, 12], atol=0.25)
        np.testing.assert_allclose(mean[2], np.tile([1, -2], (49, 1)), atol=1e-6)
        self.assertTrue((np.linalg.eigvalsh(cov) > 0).all())
        self.assertGreater(np.ptp(s[:, 0, -1], axis=0).max(), 0.5)  # really different futures
        # The same people get the same scenarios next time, in any order.
        order = [2, 0, 1]
        predict(*[np.asarray(a)[order] for a in call], keys=["5", "3", "8"])
        np.testing.assert_allclose(predict.scenarios, s[:, order], atol=1e-4)
        # Somebody else in the way changes what a person may do.
        predict(*[np.asarray(a)[:1] for a in call], keys=["3"])
        self.assertGreater(np.abs(predict.scenarios[:, 0] - s[:, 0]).max(), 0.01)

    def test_jmid_message_carries_the_scenarios_of_known_and_new_people(self):
        node = self.dual_node()
        node.predict = stgcnn_core.JointPredictor(PKG / "model", TEST_BACKEND)
        self.addCleanup(node.predict.close)
        for ms in range(0, 900, 100):
            known = (2.01, -1 + 0.8 * ms / 1000, 0.8, 0, -1)
            self.send_fused(node, ms, [known, (1.5, 0.3, -0.5, 0, -1)][:1 + (ms == 800)], std=0.3)
        for person in self.sent(node)[0]:
            s = np.reshape([person.scenario_x, person.scenario_y], (2, stgcnn_core.SCENARIOS, 13))
            mean, var = s.mean(1), s.var(1)
            np.testing.assert_allclose(mean, [person.mean_x[::4], person.mean_y[::4]], atol=1e-3)
            np.testing.assert_allclose(var[0, 6:], person.cov_xx[24::4], rtol=0.25, atol=0.02)

    def test_jmid_risk_forecasts_exactly_like_jmid(self):
        profile = stgcnn_core.PROFILES["jmid_risk"]
        self.assertEqual(dataclasses.replace(profile, name="jmid"), stgcnn_core.JMID)
        predictors = [stgcnn_core.JointPredictor(PKG / "model", TEST_BACKEND, profile=p) for p in (stgcnn_core.JMID, profile)]
        t = np.arange(-28, 1)[:, None] * 0.1
        walk = np.stack([t * [0.9, 0.2] + [2, 1], t * [-0.8, 0.0] + [4, 1.5]])
        for p in predictors:
            self.addCleanup(p.close)
            p(walk[:, -8:], walk[:, ::4], [[0.9, 0.2], [-0.8, 0]], [False] * 2, keys=["3", "8"])
        np.testing.assert_array_equal(predictors[0].scenarios, predictors[1].scenarios)
        self.assertEqual(predictors[1].profile.name, "jmid_risk")

    def test_joint_checkpoint_is_checked(self):
        path = PKG / "model" / stgcnn_core.JOINT.filename
        self.assertIs(stgcnn_core.checked_profile(path, path.read_bytes()), stgcnn_core.JOINT)
        with self.assertRaisesRegex(ValueError, "checksum"):
            stgcnn_core.checked_profile(path, path.read_bytes() + b"x")

    def test_far_checkpoint_is_checked(self):
        path = PKG / "model" / stgcnn_core.FAR.filename
        self.assertIs(stgcnn_core.checked_profile(path, path.read_bytes()), stgcnn_core.FAR)
        with self.assertRaisesRegex(ValueError, "checksum"):
            stgcnn_core.checked_profile(path, path.read_bytes() + b"x")

    def dual_node(self, **options):
        """V4+ on fused people. fused_ids=False and warm_start=False make it V4."""
        node = self.make_node(DUAL)
        node.source, node.humans, node.mode, node.planning = "fused", MagicMock(), "mppi", "predictive"
        for key, value in options.items():
            setattr(node, key, value)
        node.reset_stream()
        node.tf.lookup_transform.return_value = TransformStamped()
        node.predict = DualPredictor(PKG / "model", TEST_BACKEND)
        self.addCleanup(node.predict.close)
        return node

    def spread_of(self, person):
        cov = np.array([[person.cov_xx, person.cov_xy], [person.cov_xy, person.cov_yy]])
        self.assertEqual(cov.shape, (2, 2, 49))
        return cov.transpose(2, 0, 1)

    def test_v4_plus_sends_new_people_with_more_uncertainty_than_known_ones(self):
        node = self.dual_node()
        for ms in range(0, 900, 100):
            y = -1 + 0.8 * ms / 1000
            state = self.send_fused(node, ms, [(2.01, y, 0.8, 0, -1)], [9], std=0.3)
            person, = self.sent(node)[0]
            self.assertEqual((person.id, person.standing), (9, False))
            if ms == 0:
                new = person
                np.testing.assert_allclose(new.mean_x, 2.01, atol=1e-6)
                np.testing.assert_allclose(new.mean_y, y + 0.08 * np.arange(49), atol=1e-5)
                np.testing.assert_allclose([new.x, new.y], [new.mean_x[:13], new.mean_y[:13]])
                self.assertEqual(state["warming_tracks"][0]["forecast_source"], "velocity")
                planes = self.sent(node)[1]  # 12 steps of 200 ms: the grid follows them, it is no longer at the start
                self.assertGreater(planes[6, 60:].max(), planes[6, 40, 100])
        self.assertEqual((state["warming_tracks"], state["tracks"][0]["forecast_source"]), ([], "model"))
        # Larger in every direction and at every time, by at least the uncertainty of the fusion's velocity.
        extra = self.spread_of(new) - self.spread_of(person)
        at = np.arange(49) * 0.1
        self.assertTrue((np.linalg.eigvalsh(extra)[:, 0] >= 0.99 * (0.3 * at) ** 2 - 1e-4).all())

    def test_v4_plus_new_person_does_not_change_the_forecast_of_others(self):
        alone, both = self.dual_node(), self.dual_node()
        for ms in range(0, 900, 100):
            known = (2.01, -1 + 0.8 * ms / 1000, 0.8, 0, -1)
            self.send_fused(alone, ms, [known], std=0.3)
            self.send_fused(both, ms, [known, (1.5, 0.3, -0.5, 0, -1)][:1 + (ms == 800)], std=0.3)
        (a,), (b, new) = self.sent(alone)[0], self.sent(both)[0]
        self.assertEqual((a, new.id), (b, 2))

    def test_v4_plus_keeps_unreliable_new_people_on_the_grid_only(self):
        for vy, std in ((0.8, 0.36), (float("nan"), 0.1), (0.8, 0.0)):
            node = self.dual_node()
            state = self.send_fused(node, 0, [(2.01, 0.01, vy, 0, -1)], std=std)
            self.assertEqual(len(self.sent(node)[0]), 0)
            self.assertGreater(self.cost_at(node, 12, 2.01, 0.01), 50)
            self.assertEqual(state["warming_tracks"][0]["forecast_source"], "hold")

    def test_v4_plus_long_history_has_only_real_measurements(self):
        node, stamps = self.dual_node(), []
        for ms in range(0, 3300, 100):
            age = 0.0 if ms <= 3000 else (ms - 3000) / 1000
            # The fusion claims a sudden 3 m/s once the sensors are gone. None of that was measured.
            y = 0.5 * min(ms, 3000) / 1000 + 3 * age
            self.send_fused(node, ms, [(2, y, 0.5 if not age else 3.0, age, -1)], std=0.1)
            stamps.append(ms)
        long = node.tracker.long_history("1", 10**9 + 3200 * 10**6, np.array([2, y]), ETH.step_ns)
        np.testing.assert_allclose(long[:, 1], 0.5 * (3.0 - 0.4 * np.arange(7, -1, -1)), atol=1e-6)
        np.testing.assert_allclose(long[:, 0], 2)

    def test_switches_off_give_v4(self):
        node = self.dual_node(fused_ids=False, warm_start=False)
        for ms in range(0, 900, 100):
            self.send_fused(node, ms, [(2.01, -1 + 0.8 * ms / 1000, 0.8, 0, -1)], [9], std=0.3)
            self.assertEqual([f.id for f in self.sent(node)[0]], [1] * (ms >= 700))  # own IDs, new people unseen
        for source, fused_ids, noise in (("yolo_rgbd", False, None), ("yolo_rgbd", True, tracking.camera_noise)):
            node.source, node.fused_ids = source, fused_ids
            node.reset_stream()
            self.assertIs(node.tracker.noise, noise)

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


class RangeNoiseTests(unittest.TestCase):
    """RGB-D noise grows with range, so association must too. Uses the fusion's own camera model."""

    CONFIG = PKG.parent / "dynamuhsim_perception/config/dynamic_perception.yaml"

    def walk(self, people, distance, sigma, seed, noise):
        """15 Hz for 4 s. Returns IDs created and how many of them covered two people."""
        rng = np.random.default_rng(seed)
        tracker, owners = Tracker(noise=noise), {}
        for k in range(60):
            xy = np.array([p(distance, k / 15 - 2) for p in people]) + rng.normal(0, sigma, (len(people), 2))
            order = rng.permutation(len(people))
            tracker.step(10**12 + round(k * 1e9 / 15), np.zeros(2), xy[order])
            for key, track in tracker.tracks.items():
                owner = np.flatnonzero((xy == track.samples[-1][1]).all(axis=1))
                owners.setdefault(key, set()).update(owner.tolist())
        return tracker.counter, sum(len(v) > 1 for v in owners.values())

    def test_noise_model_matches_the_fusion_config(self):
        cfg = yaml.safe_load(self.CONFIG.read_text())["sensor_fusion_node"]["ros__parameters"]["fusion"]
        for name, value in tracking.CAMERA.items():
            self.assertEqual(value, cfg[f"camera_{name}"], name)
        for xy, depth, lateral in (([2, 0], 0, 1), ([0, 4], 1, 0), ([20, 0], 0, 1)):
            d = min(np.linalg.norm(xy), 8)
            r = tracking.camera_noise(np.array(xy, float))
            self.assertAlmostEqual(np.sqrt(r[depth, depth]), 0.03 + 0.012 * d * d)
            self.assertAlmostEqual(np.sqrt(r[lateral, lateral]), 0.03 + 0.015 * d)
            self.assertAlmostEqual(r[0, 1], 0)
        diagonal = tracking.camera_noise(np.array([2., 2.]))
        self.assertGreater(diagonal[0, 1], 0)  # depth error points away from the camera

    def test_straight_walk_keeps_its_id_at_range(self):
        for sigma in (0.05, 0.08, 0.10, 0.14):
            distance = np.sqrt((sigma - 0.03) / 0.012)  # where the model predicts this deviation
            runs = [self.walk([lambda d, u: (d, u)], distance, sigma, seed, tracking.camera_noise)[0] for seed in range(40)]
            self.assertLessEqual(np.mean(np.array(runs) > 1), 0.10, sigma)

    def test_wider_gate_does_not_swap_people_more(self):
        scenes = {"side by side": [lambda d, u: (d, u), lambda d, u: (d + .6, u)],
                  "crossing": [lambda d, u: (d, u), lambda d, u: (d + .3, -u)],
                  "meeting": [lambda d, u: (d, -abs(u) - .25), lambda d, u: (d + .1, abs(u) + .25)]}
        for name, people in scenes.items():
            for sigma in (0.05, 0.14):
                distance = np.sqrt((sigma - 0.03) / 0.012)
                old, new = (np.array([self.walk(people, distance, sigma, s, noise) for s in range(40)])
                            for noise in (None, tracking.camera_noise))
                self.assertLessEqual((new[:, 1] > 0).mean(), (old[:, 1] > 0).mean() + 0.05, (name, sigma))
                self.assertLessEqual(new[:, 0].mean(), old[:, 0].mean(), (name, sigma))

    def test_people_apart_and_jumps_still_get_their_own_id(self):
        tracker = Tracker(noise=tracking.camera_noise)
        for k in range(10):
            tracker.step(10**9 + k * STEP_NS, np.zeros(2), [[3, 0]])
        tracker.step(10**9 + 10 * STEP_NS, np.zeros(2), [[3, 1.2]])  # 12 m/s is another person
        self.assertEqual(tracker.counter, 2)

    def test_only_rgbd_source_uses_range_noise(self):
        make_node = DepthTests().make_node
        for source, fused_ids, expected in (("yolo_rgbd", True, tracking.camera_noise), ("depth", True, None),
                                            ("fused", False, None)):
            node = make_node()
            node.source, node.fused_ids = source, fused_ids
            node.reset_stream()
            self.assertIs(node.tracker.noise, expected, source)


class ModelInterfaceTests(unittest.TestCase):
    """Every model maps N x 8 x 2 to N x 12 x 2. Only its time step and point counts decide what it may drive."""

    def test_predictive_depends_on_step_and_points_not_on_the_name(self):
        self.assertEqual({n: p.predictive for n, p in stgcnn_core.PROFILES.items()},
                         {"dual": True, "near_far": True, "jmid": True, "jmid_risk": True, "full52": True, "eth": False, "cv8": True, "tutr": True, "imm": True,
                          "full52_robust": True, "tutr_robust": True})
        self.assertTrue(dataclasses.replace(FULL52, name="another").predictive)
        for change in ({"step_ns": 400_000_000}, {"predicted": 20}, {"observed": 5}):
            self.assertFalse(dataclasses.replace(FULL52, **change).predictive, change)
        stgcnn_node.check_planning("predictive", "mppi", stgcnn_core.CV8)
        stgcnn_node.check_planning("grid", "shadow", ETH)
        for planning, mode, profile in (("predictive", "mppi", ETH), ("predictive", "shadow", FULL52), ("other", "mppi", FULL52)):
            with self.assertRaises(ValueError):
                stgcnn_node.check_planning(planning, mode, profile)

    def test_forecast_rejects_a_model_with_another_output(self):
        ready = {"1": np.zeros((8, 2)), "2": np.ones((8, 2))}
        for bad in (np.zeros((2, 20, 2)), np.zeros((1, 12, 2)), np.full((2, 12, 2), np.nan)):
            with self.assertRaises(ValueError):
                forecast(lambda h: bad, ready, {})

    def test_cv8_is_the_least_squares_line_through_eight_points(self):
        cv8 = stgcnn_core.ConstantVelocity()
        self.addCleanup(cv8.close)
        self.assertEqual((cv8.profile.name, cv8.backend), ("cv8", "cpu"))
        t = np.arange(-7, 1) * .1
        line = np.stack([np.c_[1 + .5 * t, 2 - 1.2 * t], np.tile([3., 4.], (8, 1))])
        ahead = np.arange(1, 13) * .1
        out = cv8(line)
        self.assertEqual(out.shape, (2, 12, 2))
        np.testing.assert_allclose(out[0], np.c_[1 + .5 * ahead, 2 - 1.2 * ahead], atol=1e-5)
        np.testing.assert_allclose(out[1], np.tile([3., 4.], (12, 1)), atol=1e-5)
        noisy = line + np.random.default_rng(1).normal(0, .05, line.shape)
        for h, path in zip(noisy, cv8(noisy)):
            for axis in (0, 1):
                np.testing.assert_allclose(path[:, axis], np.polyval(np.polyfit(t, h[:, axis], 1), ahead), atol=1e-5)
        for bad in (np.zeros((1, 7, 2)), np.zeros((0, 8, 2)), np.full((1, 8, 2), np.inf)):
            with self.assertRaises(ValueError):
                cv8(bad)

    def test_cv8_drives_the_predictive_grid_through_the_node(self):
        helper = DepthTests()
        node = helper.fused_node()
        node.predict = stgcnn_core.ConstantVelocity()
        node.profile, node.mode, node.planning = node.predict.profile, "mppi", "predictive"
        node.reset_stream()
        for ms in range(0, 1000, 100):
            state = helper.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, 0, -1)])
        self.assertEqual((state["social_profile"], state["model"], state["backend"]), ("cv8", "cv", "cpu"))
        grid = node.grid.publish.call_args.args[0]
        forecast_, = grid.forecasts
        self.assertEqual((grid.step_ns, forecast_.id), (STEP_NS, 1))
        np.testing.assert_allclose(forecast_.y, .45 + .05 * np.arange(13), atol=1e-5)
        caption = node.paths.publish.call_args.args[0].markers[1].text
        self.assertIn("Constant velocity cv8", caption)
        self.assertNotIn("STGCNN", caption)


class ImmNodeTests(unittest.TestCase):
    """The filter itself is tested in check_imm.py. Here: what the node gives it."""

    def imm_node(self, config=""):
        from unittest.mock import patch
        from ros_predictor import load_predictor

        node = DepthTests().fused_node()
        with patch("ros_predictor.get_package_share_directory", return_value=str(PKG)):
            node.predict = load_predictor("imm", config)
        node.profile, node.mode, node.planning = node.predict.profile, "mppi", "predictive"
        node.reset_stream()
        return node

    def test_states_follow_measurements_not_the_fusion_prediction(self):
        node, helper = self.imm_node(), DepthTests()
        for ms in range(0, 1000, 100):
            state = helper.send_fused(node, ms, [(2, ms / 1000, 1.0, 0, -1)])
        track, = state["tracks"]
        self.assertEqual((state["social_profile"], state["backend"], track["forecast_source"]), ("imm", "cpu", "model"))
        self.assertAlmostEqual(sum(track["model_probability"].values()), 1, places=5)
        self.assertEqual(np.shape(track["covariance"]), (12, 3))
        np.testing.assert_allclose(track["nn"][-1], [2, 2.1], atol=.1)
        self.assertEqual(len(node.grid.publish.call_args.args[0].forecasts), 1)
        self.assertIn("Kalman CV+CT imm", node.paths.publish.call_args.args[0].markers[1].text)
        # The fusion walks on without a measurement. The person keeps a forecast, the state keeps its time.
        stamp = node.predict.states["1"].stamp
        helper.send_fused(node, 1100, [(2, 1.1, 1.0, .2, -1)])
        self.assertEqual(node.predict.states["1"].stamp, stamp)
        helper.send_fused(node, 1200, [])
        helper.send_fused(node, 1700, [])
        self.assertEqual(node.predict.states, {})

    def test_clock_reset_drops_every_state(self):
        node, helper = self.imm_node(), DepthTests()
        for ms in range(0, 1000, 100):
            helper.send_fused(node, ms, [(2, ms / 1000, 1.0, 0, -1)])
        node.reset_stream()
        helper.send_fused(node, 1100, [(3, 0, 0, 0, -1)])
        np.testing.assert_allclose(node.predict.states["1"].x[:, :4], [[3, 0, 0, 0]] * 2, atol=1e-9)

    def test_extrapolated_fused_positions_are_refused(self):
        with self.assertRaisesRegex(ValueError, "social_fused_ids"):
            stgcnn_node.check_measurements(True, "fused", False)
        for stateful, source, fused_ids in ((True, "fused", True), (True, "yolo_rgbd", False), (False, "fused", False)):
            stgcnn_node.check_measurements(stateful, source, fused_ids)

    def test_another_config_file_can_be_given(self):
        import tempfile
        values = yaml.safe_load((PKG / "config/imm.yaml").read_text())
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "mine.yaml"
            path.write_text(yaml.safe_dump({**values, "max_speed_mps": 1.25}))
            self.assertEqual(self.imm_node(str(path)).predict.config.max_speed_mps, 1.25)
            path.write_text("max_speed_mps: 1.25\n")
            with self.assertRaisesRegex(ValueError, "Missing"):
                self.imm_node(str(path))


class TutrTests(unittest.TestCase):
    """TUTR behind the common interface, against the exported one-person graph and the AI repository."""

    @classmethod
    def setUpClass(cls):
        from ros_predictor import MODELS
        from tutr_core import Tutr

        cls.path = PKG / "model/tutr.onnx"
        cls.predict = Tutr(cls.path, backend="cpu")
        cls.models = MODELS

    @staticmethod
    def crowd(n, seed):
        """People within a few metres of each other, walking, turning or standing, with position noise."""
        rng = np.random.default_rng(seed)
        t = np.arange(-7, 1) * .1
        speed, heading, turn = rng.uniform(0, 1.6, n), rng.uniform(-np.pi, np.pi, n), rng.normal(0, .8, n)
        speed[rng.random(n) < .2] = 0
        angle = heading[:, None] + turn[:, None] * t
        xy = np.stack([np.cos(angle), np.sin(angle)], -1) * (speed[:, None] * t)[..., None]
        return (rng.uniform(-3, 3, (n, 1, 2)) + xy + rng.normal(0, .03, (n, 8, 2))).astype(np.float32)

    def exported(self, histories):
        """Reference: the exported graph untouched, one person per run, as in the original node."""
        import onnxruntime as ort
        from tutr_core import pack

        net = ort.InferenceSession(self.path.read_bytes(), providers=["CPUExecutionProvider"])
        futures, modes = [], []
        for i in range(len(histories)):
            scene = histories[[i] + [j for j in range(len(histories)) if j != i]]
            ped, neighbours, mask, centre, rot = pack(scene[None])
            paths, logits = net.run(["paths", "logits"], {"ped": ped, "neighbours": neighbours, "mask": mask})
            modes.append(int(logits[0].argmax()))
            futures.append(paths[0, modes[-1]] @ rot[0].T + centre[0])
        return np.array(futures), modes

    def test_reference_outputs_of_the_ai_repository(self):
        # social_mppi.models.Predictor("tutr"), as recorded in feat/e09-rgbd-tutr-mppi.
        futures = self.predict(np.arange(32).reshape(2, 8, 2) * .04)
        np.testing.assert_allclose(futures[:, -1], [[1.601912, 1.5041178], [2.2609627, 2.1396072]], atol=1e-4)
        np.testing.assert_equal(self.predict.modes, [41, 41])
        t = np.linspace(0, .7, 8)
        futures = self.predict(np.stack([np.c_[1.5 + 0 * t, -.6 + t], np.c_[2 - .8 * t, .4 + 0 * t],
                                         np.c_[1.2 + .5 * t, .9 - .5 * t]]))
        np.testing.assert_allclose(futures[:, -1], [[1.4859371, 1.2518954], [.6155284, .5675806],
                                                    [2.0023379, -.1547303]], atol=1e-4)
        np.testing.assert_allclose(futures[:, 5], [[1.4990155, .684075], [1.0030934, .4593492],
                                                   [1.7927318, .216454]], atol=1e-4)
        np.testing.assert_equal(self.predict.modes, [11, 17, 17])

    def test_one_batch_equals_one_run_per_person(self):
        for n in (1, 2, 8, 12):
            for seed in range(5):
                histories = self.crowd(n, seed)
                expected, modes = self.exported(histories)
                actual = self.predict(histories)
                self.assertEqual((actual.shape, actual.dtype), ((n, 12, 2), np.float32))
                self.assertLess(np.abs(actual - expected).max(), 1e-4, (n, seed))
                np.testing.assert_equal(self.predict.modes, modes)

    def test_people_beyond_two_metres_do_not_change_a_forecast(self):
        near = self.crowd(2, 3)
        far = np.concatenate([near, near[:1] + 9])
        np.testing.assert_allclose(self.predict(far)[:2], self.predict(near), atol=1e-5)

    def test_invalid_input_and_output_are_rejected(self):
        for bad in (np.zeros((1, 7, 2)), np.zeros((0, 8, 2)), np.full((1, 8, 2), np.nan)):
            with self.assertRaises(ValueError):
                self.predict(bad)
        from tutr_core import Tutr
        broken = Tutr(self.path, backend="cpu")
        for paths, logits in ((np.zeros((1, 50, 12, 2)), np.zeros((1, 50))), (np.zeros((2, 50, 12, 2)), np.full((2, 50), np.nan))):
            broken.infer = lambda *_, out=(paths, logits): out
            with self.assertRaisesRegex(ValueError, "output"):
                broken(np.zeros((2, 8, 2)))

    def test_mode_is_reported_only_by_models_that_have_modes(self):
        ready = {"7": self.crowd(1, 1)[0], "9": self.crowd(1, 2)[0] + 1}
        _, tracks = forecast(self.predict, ready, {})
        self.assertEqual([t["mode"] for t in tracks], [int(m) for m in self.predict.modes])
        self.assertIs(type(tracks[0]["mode"]), int)
        _, tracks = forecast(stgcnn_core.ConstantVelocity(), ready, {})
        self.assertNotIn("mode", tracks[0])

    def test_tutr_drives_the_predictive_grid_through_the_node(self):
        helper = DepthTests()
        node = helper.fused_node()
        node.predict = self.predict
        node.profile, node.mode, node.planning = self.predict.profile, "mppi", "predictive"
        node.reset_stream()
        for ms in range(0, 1000, 100):
            state = helper.send_fused(node, ms, [(2, 0.5 * ms / 1000, 0.5, 0, -1)])
        self.assertEqual((state["social_profile"], state["model"], state["step_ns"]), ("tutr", "tutr", STEP_NS))
        self.assertIn(state["tracks"][0]["mode"], range(50))
        self.assertEqual(len(node.grid.publish.call_args.args[0].forecasts), 1)
        caption = node.paths.publish.call_args.args[0].markers[1].text
        self.assertIn("TUTR", caption)
        self.assertNotIn("STGCNN", caption)

    def test_half_precision_graph_keeps_float_tensors_outside_and_stays_close(self):
        """The TensorRT engine is built from this graph. ONNX Runtime rounds every node to FP16, so it shows the error."""
        import onnxruntime as ort
        from tutr_core import HALF_TOLERANCE, pack
        from tutr_onnx import batched

        full, half = (ort.InferenceSession(batched(self.path.read_bytes(), half=h), providers=["CPUExecutionProvider"])
                      for h in (False, True))
        self.assertEqual({i.type for i in (*half.get_inputs(), *half.get_outputs())}, {"tensor(float)"})
        for n in (1, 2, 8, 12):
            h = self.crowd(n, n)
            scenes = np.stack([h[[i] + [j for j in range(n) if j != i]] for i in range(n)])
            feed = dict(zip(("ped", "neighbours", "mask"), pack(scenes)))
            for a, b, limit in zip(full.run(["paths", "logits"], feed), half.run(["paths", "logits"], feed), HALF_TOLERANCE):
                self.assertTrue(np.isfinite(b).all())
                self.assertLess(np.abs(a - b).max(), limit)

    def test_every_profile_has_a_loader(self):
        self.assertEqual(set(self.models), {p.model for p in stgcnn_core.PROFILES.values() if p.filename})


class SocialCheckTests(unittest.TestCase):
    """Limits of the read-only diagnostic. Its ROS wiring needs a live graph."""

    def grid(self, **changes):
        msg = TimedGrid(header=Header(frame_id="odom"), step_ns=STEP_NS, width=120, height=120,
                        data=bytes(13 * 120 * 120))
        msg.header.stamp.sec = 1
        for key, value in changes.items():
            setattr(msg, key, value)
        return msg

    def test_arrival_limit_follows_what_the_node_accepts(self):
        for source, limit in (("yolo_rgbd", 250), ("depth", 250), ("fused", 400)):
            args = social_check.arguments(["--source", source])
            for age, valid in ((-1, False), (0, True), (limit - 1, True), (limit, True), (limit + 1, False)):
                self.assertEqual(social_check.valid_grid(self.grid(), age, args.source), valid, (source, age))
        self.assertEqual(social_check.arguments([]).source, "yolo_rgbd")
        for changes in ({"header": Header(frame_id="map")}, {"width": 60}, {"step_ns": 50_000_000}, {"data": b""}):
            self.assertFalse(social_check.valid_grid(self.grid(**changes), 10, "fused"))

    def test_expiry_is_judged_when_the_next_grid_arrives(self):
        # RGB-D keeps its 250 ms rule. Fused grids are usable for as long as the MPPI critic scores them.
        for source, limit in (("yolo_rgbd", 250), ("depth", 250), ("fused", 600)):
            for total, count in ((limit - 1, 0), (limit, 0), (limit + 1, 1)):
                # Between two grids, and between the last grid and the end of the check.
                self.assertEqual(social_check.expirations([150, 10], [total - 150], 0, source), count)
                self.assertEqual(social_check.expirations([10, 150], [20], total - 150, source), count)
        self.assertEqual(social_check.expirations([], [], 5000, "fused"), 0)

    def test_fused_people_match_the_forecaster(self):
        msg = FusedObjectArray(header=Header(frame_id="odom"))
        for class_id, state, confidence in ((1, 1, 0.9), (1, 2, 0.25), (1, 0, 0.9), (0, 1, 0.9), (1, 1, 0.24)):
            msg.objects.append(FusedObject(class_id=class_id, tracking_state=state, semantic_confidence=confidence))
        self.assertEqual(len(social_check.fused_people(msg)), len(fused_points(msg)))
        self.assertEqual(len(social_check.fused_people(msg)), 2)

    def test_sensor_ages_are_reported_for_each_person(self):
        ages = social_check.SensorAges()
        for lidar, camera in ((0.0, -1.0), (0.1, 0.0), (0.2, 0.066), (0.0, 0.133)):
            msg = FusedObjectArray(header=Header(frame_id="odom"))
            for i, (a, b) in enumerate(((lidar, camera), (-1.0, 0.05))):
                msg.objects.append(FusedObject(id=7 + i, class_id=1, tracking_state=1, semantic_confidence=0.9,
                                               lidar_age_s=a, camera_age_s=b))
            msg.objects.append(FusedObject(id=9, class_id=0, tracking_state=1, semantic_confidence=0.9))  # not a person
            ages.add(social_check.fused_people(msg))
        report = ages.report()
        self.assertEqual(set(report), {"7", "8"})
        self.assertEqual(report["7"], {
            "messages": 4,
            "lidar": {"never_measured": 0, "last_ms": 0.0, "p95_ms": 200.0, "max_ms": 200.0},
            "camera": {"never_measured": 1, "last_ms": 133.0, "p95_ms": 133.0, "max_ms": 133.0}})
        # Seen by the camera only: no LiDAR age may be invented.
        self.assertEqual(report["8"]["lidar"], {"never_measured": 4, "last_ms": None, "p95_ms": None, "max_ms": None})
        self.assertEqual(report["8"]["camera"]["max_ms"], 50.0)

    def test_status_reports_measurement_age_sources_and_switches(self):
        summary = social_check.StatusSummary("fused", "shadow")
        row = {"id": "4", "held": False, "forecast_source": "model"}
        state = {"source": "fused", "mode": "shadow", "model": "stgcnn", "tracks": [row], "compute_ms": 1.0,
                 "peak_rss_mib": 90.0, "age_ms": 120.0, "fused_ids": True, "warm_start": True,
                 "warming_tracks": [{"id": "5", "forecast_source": "velocity"}, {"id": "6", "forecast_source": "hold"}],
                 "measurement_age_ms": {"4": 30.0, "5": 480.0, "6": 0.0}}
        summary.add(state)
        summary.add({**state, "source": "yolo_rgbd"})  # another run on the same topic
        other = social_check.StatusSummary("fused", "shadow")
        other.add({**state, "model": "cv", "social_profile": "cv8"})  # any model behind the common interface
        self.assertEqual(other.report()["social_profiles"], {"cv8": 1})
        # E0 reports no measurement ages and rows from before this field existed have no source.
        summary.add({**state, "fused_ids": False, "warm_start": False, "measurement_age_ms": None,
                     "tracks": [{"id": "4", "held": True}], "warming_tracks": [{"id": "5"}]})
        report = summary.report()
        self.assertEqual(report["status_sources"], {"fused": 2, "yolo_rgbd": 1})
        self.assertEqual((report["status_frames"], report["moving_forecasts"]), (2, 1))
        self.assertEqual(report["moving_frames_by_id"], {"4": 1})
        self.assertEqual(report["forecast_sources"], {"model": 1, "velocity": 1, "hold": 1, "unknown": 2})
        self.assertEqual((report["measurement_age_p95_ms"], report["publish_age_p95_ms"]), (480.0, 120.0))
        self.assertEqual(report["fused_configurations"], {"E2": 1, "E0": 1})


if __name__ == "__main__":
    unittest.main()
