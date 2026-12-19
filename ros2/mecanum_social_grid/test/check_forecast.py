"""Offline tests for the RGB-D + TUTR pipeline. No ROS graph, camera or GPU required."""

import json
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
from dynamuhsim_perception_msgs.msg import HumanDetection, HumanDetectionArray
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from tf2_ros import TransformException

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from tracking import Tracker, assign
from tutr_core import STEP_NS, Predictor, forecast, pack, raster, world
from tutr_node import SELF_TEST, SocialRgbd, people

CAMERA = "camera_color_optical_frame"


def detections(points, stamp=1_000_000_000, frame="odom", pose=True, label="person"):
    header = Header(frame_id=frame)
    header.stamp.sec, header.stamp.nanosec = divmod(stamp, 10**9)
    msg = HumanDetectionArray(header=header, camera_frame_id=CAMERA)
    for x, y in points:
        d = HumanDetection(class_name=label, class_id=0, confidence=0.8)
        d.position_odom.x, d.position_odom.y = float(x), float(y)
        d.has_odom_pose = pose
        msg.detections.append(d)
    return msg


class CoreTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.predict = Predictor(PKG / "model/tutr.onnx")

    def test_reference_outputs(self):
        # Reference values from social_mppi.models.Predictor("tutr") in the AI repository.
        sample = np.arange(32).reshape(2, 8, 2) * 0.04
        futures, modes = self.predict(sample)
        np.testing.assert_allclose(futures[:, -1], SELF_TEST, atol=1e-4)
        t = np.linspace(0, 0.7, 8)
        h = np.stack(
            [
                np.c_[1.5 + 0 * t, -0.6 + 1.0 * t],
                np.c_[2.0 - 0.8 * t, 0.4 + 0 * t],
                np.c_[1.2 + 0.5 * t, 0.9 - 0.5 * t],
            ]
        )
        futures, modes = self.predict(h)
        np.testing.assert_allclose(
            futures[:, -1],
            [[1.4859371, 1.2518954], [0.6155284, 0.5675806], [2.0023379, -0.1547303]],
            atol=1e-4,
        )
        np.testing.assert_allclose(
            futures[:, 5],
            [[1.4990155, 0.684075], [1.0030934, 0.4593492], [1.7927318, 0.216454]],
            atol=1e-4,
        )
        np.testing.assert_equal(modes, [11, 17, 17])

    def test_pack_roundtrip_and_neighbours(self):
        far = np.full((8, 2), 9.0)
        target = np.c_[np.linspace(0, 0.7, 8), np.zeros(8)]
        ped, ns, mask, center, rot = pack([[target, target + 0.5, far]])
        self.assertEqual(ped.shape, (1, 8, 2))
        self.assertEqual(ns.shape, (1, 8, 8, 2))
        # Target and the near neighbour only; the far person and padding are masked.
        np.testing.assert_equal(mask[0, :3, :3], [[1, 1, 0], [1, 1, 0], [0, 0, 0]])
        np.testing.assert_allclose(world(ped[0], center[0], rot[0]), target, atol=1e-6)
        with self.assertRaises(ValueError):
            self.predict(np.full((1, 8, 2), np.nan))

    def test_stillness_and_warmup(self):
        h = np.tile([0.2, 0.4], (8, 1))
        paths, tracks = forecast(self.predict, {"9": h}, {"3": np.zeros(2)})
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


class NodeTests(unittest.TestCase):
    def test_people_filter(self):
        msg = detections([[1.0, 0.0], [2.0, 1.0]])
        msg.detections[1].class_name = "chair"
        points, persons = people(msg)
        np.testing.assert_allclose(points, [[1.0, 0.0]])
        self.assertEqual(persons, 1)
        np.testing.assert_equal(people(detections([]))[0].shape, (0, 2))
        for bad in [
            detections([[1, 0]], frame="map"),
            detections([[1, 0]], pose=False),
            detections([[float("nan"), 0]]),
        ]:
            with self.assertRaises(ValueError):
                people(bad)

    def make_node(self, predict=None):
        # Exercise the subscriber callbacks with a controlled clock and TF buffer.
        node = SocialRgbd.__new__(SocialRgbd)
        node.reset_stream()
        node.predict = predict
        node.last_now = 0
        node.rejected = 0
        node.get_clock = MagicMock()
        node.get_logger = MagicMock()
        node.detections = MagicMock()
        node.count_publishers = MagicMock(return_value=1)
        node.grid, node.mask, node.paths, node.slice, node.status = [
            MagicMock() for _ in range(5)
        ]
        node.tf = MagicMock()
        return node

    def test_stamp_and_publisher_guards(self):
        node = self.make_node()
        node.get_clock().now().nanoseconds = 3_000_000_000
        node.tf.lookup_transform.side_effect = TransformException("waiting")
        for stamp in [0, 2_749_999_999, 3_000_000_001]:
            node.receive(detections([], stamp=stamp))
        self.assertFalse(node.pending)
        msg = detections([[1, 0]], stamp=2_900_000_000)
        node.receive(msg)
        node.receive(msg)
        self.assertEqual(len(node.pending), 1)
        node.receive(detections([[1, 0]], stamp=2_950_000_000, pose=False))
        self.assertEqual(len(node.pending), 1)
        node.count_publishers.return_value = 2
        node.receive(detections([], stamp=3_000_000_000))
        self.assertFalse(node.pending)
        node.grid.publish.assert_not_called()

    def test_wait_expiry_and_clock_reset(self):
        node = self.make_node()
        node.tf.lookup_transform.side_effect = TransformException("waiting")
        node.get_clock().now().nanoseconds = 1_010_000_000
        node.receive(detections([[1, 0]]))
        self.assertTrue(node.pending)
        node.get_clock().now().nanoseconds = 1_250_000_001
        node.process()
        self.assertFalse(node.pending)
        node.grid.publish.assert_not_called()
        node.get_clock().now().nanoseconds = 1_000_000_000
        node.process()
        self.assertEqual(node.last_stamp, 0)

    def test_full_pipeline_with_lagging_tf(self):
        node = self.make_node(Predictor(PKG / "model/tutr.onnx"))
        robot = TransformStamped()
        camera = TransformStamped()
        camera.transform.translation.x = 0.075
        camera.transform.translation.z = 0.21

        def lookup(target, frame, when):
            self.assertEqual(target, "odom")
            if when.nanoseconds > node.get_clock().now().nanoseconds - 80_000_000:
                raise TransformException("waiting for odometry")
            return {"base_footprint": robot, CAMERA: camera}[frame]

        node.tf.lookup_transform.side_effect = lookup
        # One person crossing 1.6 m ahead at 0.6 m/s, detector at 15 FPS.
        for i in range(17):
            stamp = 1_000_000_000 + round(i * 1e9 / 15)
            node.get_clock().now().nanoseconds = stamp
            node.receive(detections([[1.6, i * 0.04 - 0.3]], stamp=stamp))
        grid = node.grid.publish.call_args.args[0]
        self.assertEqual(grid.header.frame_id, "odom")
        self.assertEqual(grid.header.stamp.nanosec, round(14 * 1e9 / 15))
        self.assertEqual(len(grid.data), 13 * 120 * 120)
        self.assertEqual(max(grid.data), 100)
        state = json.loads(node.status.publish.call_args.args[0].data)
        self.assertEqual((state["source"], state["model"]), ("rgbd", "tutr"))
        (track,) = state["tracks"]
        self.assertFalse(track["held"])
        self.assertEqual(len(track["history"]), 8)
        self.assertEqual(len(track["nn"]), 12)
        self.assertGreater(track["nn"][-1][1], track["xy"][1])
        self.assertAlmostEqual(state["sensors"]["rgbd"]["height_m"], 0.21)
        self.assertEqual(state["rejected"], 0)
        node.paths.publish.assert_called()


if __name__ == "__main__":
    unittest.main()
