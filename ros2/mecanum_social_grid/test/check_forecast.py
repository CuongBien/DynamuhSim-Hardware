"""Offline tests for LiDAR + depth fusion and Social-STGCNN. No ROS graph or hardware."""

import json
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Header
from tf2_ros import TransformException

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from depth_geometry import read_depth, transform
from fusion_node import SocialFusion
from lidar_geometry import Pairer, drop_self_hits, fuse, lidar, read_scan
from stgcnn_core import STEP_NS, Predictor, forecast, graph, raster
from tracking import Tracker, assign

OPTICAL = "camera_depth_optical_frame"
LASER = "laser_frame"
ROTATION = [-0.5, 0.5, -0.5, 0.5]
CAMERA = transform([0, 0, 0.21], ROTATION)
LIDAR = transform([0, 0, 0.24], [0, 0, 0, 1])


def header(frame, stamp):
    h = Header(frame_id=frame)
    h.stamp.sec, h.stamp.nanosec = divmod(stamp, 10**9)
    return h


def scene(x=1.6, y=0, stamp=1_000_000_000, dtype="<u2", padding=0):
    # Only the bottom part of a pedestrian is visible above a low camera.
    im = np.full((480, 640 + padding), 4.0, np.float32)
    im[:250, :640][:, abs((np.arange(640) - 320) * x / 350 + y) < 0.18] = x
    if dtype.endswith("u2"):
        im *= 1000
    data = im.astype(dtype)
    image = Image(
        header=header(OPTICAL, stamp),
        height=480,
        width=640,
        encoding="16UC1" if dtype.endswith("u2") else "32FC1",
        is_bigendian=int(dtype.startswith(">")),
        step=data.strides[0],
        data=data.tobytes(),
    )
    info = CameraInfo(
        header=header(OPTICAL, stamp),
        height=480,
        width=640,
        p=[350.0, 0.0, 320.0, 0.0, 0.0, 350.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0],
    )
    return image, info


def ranges(x=1.6, y=0.0):
    # Solid clothing seen by the laser at the origin: one wide return.
    theta = np.linspace(-1.0, 1.0, 401)
    return np.where(abs(x * np.tan(theta) - y) < 0.18, x / np.cos(theta), 4.0)


def scan(x=1.6, y=0.0, stamp=1_000_000_000, span=0.1):
    r = ranges(x, y)
    return LaserScan(
        header=header(LASER, stamp),
        angle_min=-1.0,
        angle_max=1.0,
        angle_increment=0.005,
        time_increment=span / (len(r) - 1),
        scan_time=span,
        range_min=0.15,
        range_max=12.0,
        ranges=r.astype("f").tolist(),
    )


class GeometryTests(unittest.TestCase):
    def test_cropped_person_both_sensors(self):
        for x in (1.5, 1.6, 1.7):
            for y in (-0.3, 0.0, 0.3):
                a = lidar(ranges(x, y), -1.0, 0.005, 0.1, 6.0, LIDAR)
                np.testing.assert_allclose(a, [[x, y]], atol=0.025)
                for dtype in ("<u2", ">u2", "<f4"):
                    image, info = scene(x, y, dtype=dtype, padding=2)
                    b = read_depth(image, info, CAMERA, 0.0)
                    np.testing.assert_allclose(b, [[x, y]], atol=0.025)
                fused, count = fuse(a, b)
                self.assertEqual(count, 1)
                np.testing.assert_allclose(fused, [[x, y]], atol=0.025)

    def test_unmatched_and_assignment(self):
        a = np.array([[0.0, 0.0], [0.3, 0.0]])
        b = np.array([[0.05, 0.0], [-0.2, 0.0], [1.4, 1.0]])
        self.assertEqual(assign(a, b, 0.28), [(0, 1), (1, 0)])
        fused, n = fuse(a, b, 0.28)
        self.assertEqual((len(fused), n), (3, 2))
        fused, n = fuse(np.empty((0, 2)), b)
        self.assertEqual((len(fused), n), (3, 0))

    def test_floor_and_missing(self):
        image, info = scene()
        floor = np.full((480, 640), 4000, dtype="<u2")
        floor[260:] = (210 * 350 / (np.arange(260, 480) - 240))[:, None]
        image.data = floor.tobytes()
        self.assertEqual(len(read_depth(image, info, CAMERA, 0.0)), 0)
        image.data = bytes(len(image.data))
        with self.assertRaises(ValueError):
            read_depth(image, info, CAMERA, 0.0)
        with self.assertRaises(ValueError):
            lidar([np.inf] * 10, 0.0, 0.1, 0.1, 8.0, LIDAR)

    def test_invalid_depth(self):
        for field, value in [("step", 4), ("width", 320), ("encoding", "rgb8"), ("data", b"")]:
            image, info = scene()
            setattr(image, field, value)
            with self.assertRaises(ValueError):
                read_depth(image, info, CAMERA, 0.0)
        image, info = scene()
        with self.assertRaises(ValueError):
            read_depth(image, None, CAMERA, 0.0)
        for i, value in [(0, 0.0), (5, float("nan")), (3, 0.1), (7, 0.1)]:
            image, info = scene()
            info.p[i] = value
            with self.assertRaises(ValueError):
                read_depth(image, info, CAMERA, 0.0)
        with self.assertRaises(ValueError):
            transform([0, 0, 0], [0, 0, 0, 0])

    def test_beam_time_and_reversal(self):
        msg = scan()
        msg.angle_min, msg.angle_increment = -0.5, 0.01
        msg.time_increment = 0.001
        msg.ranges = [np.inf] * 14 + [1.6] * 13 + [np.inf] * 74
        query = []

        def tf(_, stamp):
            query.append(stamp)
            return transform([(stamp - 1e9) * 1e-9, 0, 0.24], [0, 0, 0, 1])

        forward = read_scan(msg, tf)
        self.assertEqual(query, [1_000_000_000, 1_100_000_000])
        reverse = read_scan(msg, tf, reverse_beam_time=True)
        # Same geometry, only the beam timestamps (motion compensation) change.
        np.testing.assert_allclose(reverse - forward, [[0.06, 0]], atol=0.001)
        bad = scan()
        bad.time_increment = 0.01
        with self.assertRaises(ValueError):
            read_scan(bad, tf)

    def test_self_hits(self):
        # C1 mounted 6 cm forward and yawed pi; a return 0.18 m behind the chassis
        # centre (0.17 m in front of the laser) is the robot body, 1.6 m is not.
        msg = scan()
        msg.angle_min, msg.angle_increment = 0.0, np.pi
        msg.ranges = [0.17, 1.6, float("nan")]
        mount = transform([0.06, 0, 0.24], [0, 0, 1, 0])
        kept = drop_self_hits(msg, mount, 0.145, 0.125)
        self.assertTrue(np.isnan(kept[0]))
        self.assertAlmostEqual(kept[1], 1.6, places=5)
        self.assertTrue(np.isnan(kept[2]))
        mount = transform([0.06, 0, 0.24], [0, 0, 0, 1])
        self.assertFalse(np.isnan(drop_self_hits(msg, mount, 0.145, 0.125)[0]))

    def test_pair_no_reuse_and_age(self):
        def item(key, stamp):
            return scan(stamp=stamp) if key == "lidar" else scene(stamp=stamp)[0]

        q = Pairer()
        q.add("lidar", item("lidar", 1_000_000_000))  # mid-scan 1.05 s
        q.add("depth", item("depth", 1_112_000_000))
        self.assertIsNone(q.next(1_150_000_000))
        q.add("lidar", item("lidar", 1_070_000_000))  # mid-scan 1.12 s
        t, s, d, skew = q.next(1_200_000_000)
        self.assertAlmostEqual(skew, 0.008)
        self.assertEqual(t, 1_120_000_000)
        q.consume(t)
        self.assertIsNone(q.next(1_200_000_000))
        q.add("lidar", item("lidar", 1_250_000_000))
        q.add("depth", item("depth", 1_300_000_000))
        self.assertIsNone(q.next(1_600_000_000))

    def test_lidar_only_after_wait(self):
        q = Pairer()
        q.add("depth", scene(stamp=1_000_000_000)[0])
        self.assertIsNone(q.next(1_100_000_000))  # depth never drives a frame
        q.add("lidar", scan(stamp=1_100_000_000))  # mid-scan 1.15 s, depth 150 ms away
        self.assertIsNone(q.next(1_200_000_000))  # still waiting for a partner
        q.pending = None
        t, msg, image, skew = q.next(1_270_000_000)
        self.assertEqual((t, image, skew), (1_150_000_000, None, None))
        self.assertIs(msg, q.queues["lidar"][-1][1])


class TrackingTests(unittest.TestCase):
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

    def test_limit(self):
        tracker = Tracker()
        points = [[i, 0] for i in reversed(range(15))]
        _, warm = tracker.step(STEP_NS, np.zeros(2), points)
        self.assertEqual([p[0] for p in warm.values()], list(range(12)))

    def test_graph_and_stillness(self):
        h = np.tile([0.2, 0.4], (8, 1))
        v, lap = graph([h])
        self.assertEqual(v.shape, (1, 2, 8, 1))
        self.assertFalse(lap.any())
        paths, tracks = forecast(lambda batch: np.ones((1, 12, 2)), {"9": h}, {"3": np.zeros(2)})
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


def tf(translation, xyzw=(0, 0, 0, 1)):
    msg = TransformStamped()
    t, q = msg.transform.translation, msg.transform.rotation
    t.x, t.y, t.z = translation
    q.x, q.y, q.z, q.w = xyzw
    return msg


class NodeTests(unittest.TestCase):
    def make_node(self, lag_ns=80_000_000):
        # Exercise the subscriber callbacks with a controlled clock and TF buffer.
        node = SocialFusion.__new__(SocialFusion)
        node.reset_stream()
        node.last_now = 0
        node.rejected = 0
        node.degraded = {"lidar": 0, "depth": 0}
        node.dilate = True
        node.reverse = True
        node.half_length, node.half_width = 0.145, 0.125
        node.get_clock = MagicMock()
        node.get_logger = MagicMock()
        node.images = node.calibration = node.scans = MagicMock()
        node.count_publishers = MagicMock(return_value=1)
        node.grid, node.mask, node.paths, node.slice, node.status = [MagicMock() for _ in range(5)]
        node.tf = MagicMock()
        frames = {
            ("odom", "base_footprint"): tf([0, 0, 0]),
            ("odom", OPTICAL): tf([0, 0, 0.21], ROTATION),
            ("odom", LASER): tf([0, 0, 0.24]),
            ("base_footprint", LASER): tf([0, 0, 0.24]),
        }

        def lookup(target, frame, when):
            if when.nanoseconds > node.get_clock().now().nanoseconds - lag_ns:
                raise TransformException("waiting for odometry")
            return frames[(target, frame)]

        node.tf.lookup_transform.side_effect = lookup
        return node

    def stream(self, node, depth=None, seconds=1.7):
        """10 Hz scans and 15 Hz depth of a person crossing at 0.4 m/s, in arrival order."""
        depth = depth or (lambda stamp, y: scene(y=y, stamp=stamp))
        events = []
        for i in range(int(seconds * 10)):
            start = 1_000_000_000 + i * 100_000_000
            y = (start + 50_000_000) * 4e-10 - 0.7
            events.append((start + 100_000_000, "lidar", scan(y=y, stamp=start)))
        for i in range(int(seconds * 15)):
            stamp = 1_000_000_000 + round(i * 1e9 / 15)
            msg = depth(stamp, stamp * 4e-10 - 0.7)
            if msg is not None:  # None: frame lost in transport
                events.append((stamp, "depth", msg))
        # The node's 15 ms timer also drives process() between messages.
        for i in range(int(seconds * 1e9 / 15_000_000)):
            events.append((1_000_000_000 + i * 15_000_000, "timer", None))
        for arrival, key, msg in sorted(events, key=lambda e: e[0]):
            node.get_clock().now().nanoseconds = arrival
            if key == "timer":
                node.process()
            elif key == "depth":
                image, info = msg
                node.receive_info(info)
                node.receive_depth(image)
            else:
                node.receive_scan(msg)

    def test_full_pipeline_with_lagging_tf(self):
        node = self.make_node()
        node.predict = Predictor(PKG / "model/stgcnn.onnx")
        self.stream(node)
        grid = node.grid.publish.call_args.args[0]
        self.assertEqual(grid.header.frame_id, "odom")
        self.assertEqual(len(grid.data), 13 * 120 * 120)
        self.assertEqual(max(grid.data), 100)
        state = json.loads(node.status.publish.call_args.args[0].data)
        self.assertEqual(state["source"], "fusion")
        self.assertEqual(state["matched"], 1)
        self.assertLessEqual(state["skew_s"], 0.06)
        self.assertEqual(state["degraded"], {"lidar": 0, "depth": 0})
        self.assertAlmostEqual(state["sensors"]["depth"]["height_m"], 0.21)
        self.assertAlmostEqual(state["sensors"]["lidar"]["height_m"], 0.24)
        (track,) = state["tracks"]
        self.assertFalse(track["held"])
        self.assertEqual(len(track["history"]), 8)
        self.assertEqual(len(track["nn"]), 12)
        self.assertGreater(track["nn"][-1][1], track["xy"][1])
        self.assertEqual(state["rejected"], 0)
        # Every published grid comes from a distinct, newer pair (no reuse).
        stamps = [c.args[0].header.stamp for c in node.grid.publish.call_args_list]
        ns = [s.sec * 10**9 + s.nanosec for s in stamps]
        self.assertEqual(ns, sorted(set(ns)))
        self.assertGreaterEqual(len(ns), 10)
        node.paths.publish.assert_called()

    def test_depth_unusable_keeps_lidar(self):
        node = self.make_node()
        node.predict = Predictor(PKG / "model/stgcnn.onnx")

        def blank(stamp, y):
            image, info = scene(y=y, stamp=stamp)
            image.data = bytes(len(image.data))
            return image, info

        self.stream(node, depth=blank)
        state = json.loads(node.status.publish.call_args.args[0].data)
        self.assertGreater(state["degraded"]["depth"], 0)
        self.assertEqual(state["matched"], 0)
        self.assertEqual(state["sensors"]["depth"]["candidates"], 0)
        (track,) = state["tracks"]
        self.assertFalse(track["held"])

    def test_dropped_camera_frames_keep_grid_continuous(self):
        node = self.make_node()
        node.predict = Predictor(PKG / "model/stgcnn.onnx")
        kept = []

        def lossy(stamp, y):
            kept.append(stamp)
            # Lose two of every three depth frames.
            return None if (len(kept) - 1) % 3 else scene(y=y, stamp=stamp)

        self.stream(node, depth=lossy, seconds=2.0)
        stamps = [c.args[0].header.stamp for c in node.grid.publish.call_args_list]
        ns = np.array([s.sec * 10**9 + s.nanosec for s in stamps])
        self.assertLessEqual(np.diff(ns).max(), 150_000_000)
        state = json.loads(node.status.publish.call_args.args[0].data)
        self.assertGreater(state["degraded"]["depth"], 0)
        self.assertEqual(state["degraded"]["lidar"], 0)
        (track,) = state["tracks"]  # one identity through the whole crossing
        self.assertEqual(track["id"], "1")
        self.assertFalse(track["held"])
        self.assertEqual(state["rejected"], 0)

    def test_stamp_and_publisher_guards(self):
        node = self.make_node()
        node.get_clock().now().nanoseconds = 3_000_000_000
        for stamp in [0, 2_749_999_999, 3_000_000_001]:
            node.receive_depth(scene(stamp=stamp)[0])
            node.receive_scan(scan(stamp=stamp))
        self.assertFalse(any(node.pairer.queues.values()))
        msg, _ = scene(stamp=2_900_000_000)
        node.receive_depth(msg)
        node.receive_depth(msg)
        self.assertEqual(len(node.pairer.queues["depth"]), 1)
        bad = scan(stamp=2_900_000_000)
        bad.time_increment = 0.01
        node.receive_scan(bad)
        self.assertFalse(node.pairer.queues["lidar"])
        node.count_publishers.return_value = 2
        node.receive_scan(scan(stamp=2_950_000_000))
        self.assertFalse(any(node.pairer.queues.values()))
        node.grid.publish.assert_not_called()

    def test_wait_expiry_and_clock_reset(self):
        node = self.make_node(lag_ns=10**12)  # odometry never arrives
        image, info = scene(stamp=1_000_000_000)
        node.receive_info(info)
        node.get_clock().now().nanoseconds = 1_010_000_000
        node.receive_depth(image)
        node.get_clock().now().nanoseconds = 1_100_000_000
        node.receive_scan(scan(stamp=980_000_000))
        self.assertIsNotNone(node.pairer.pending)
        node.get_clock().now().nanoseconds = 1_300_000_000
        node.process()
        self.assertIsNone(node.pairer.pending)
        node.grid.publish.assert_not_called()
        node.get_clock().now().nanoseconds = 1_000_000_000
        node.process()
        self.assertIsNone(node.info)
        self.assertEqual(node.last_stamp, {"lidar": 0, "depth": 0})

    def test_camera_qos_changes(self):
        node = self.make_node()
        node.images = MagicMock()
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


if __name__ == "__main__":
    unittest.main()
