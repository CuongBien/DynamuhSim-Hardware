"""Offline checks with the E09 message definitions and installed dependencies."""

import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
from dynamuhsim_perception_msgs.msg import TrackedObject, TrackedObjectArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from stgcnn_core import STEP_NS, Histories, forecast, graph, observations, raster
from stgcnn_node import SocialLidar


class ForecastTests(unittest.TestCase):
    def test_stamp_and_publisher_guards(self):
        node = MagicMock()
        node.last_now = 0
        node.get_clock.return_value.now.return_value.nanoseconds = 3_000_000_000
        node.history = Histories()
        node.pending = None
        node.count_publishers.return_value = 1
        msg = TrackedObjectArray()
        for frame, sec, ns in [
            ("map", 3, 0),
            ("odom", 2, 749_999_999),
            ("odom", 3, 1),
            ("odom", -1, 0),
            ("odom", 2, 1_000_000_000),
        ]:
            msg.header.frame_id = frame
            msg.header.stamp.sec = sec
            msg.header.stamp.nanosec = ns
            SocialLidar.receive(node, msg)
        node.process.assert_not_called()
        msg.header.stamp.sec = 3
        msg.header.stamp.nanosec = 0
        SocialLidar.receive(node, msg)
        SocialLidar.receive(node, msg)
        node.process.assert_called_once()
        node.count_publishers.return_value = 2
        SocialLidar.receive(node, msg)
        self.assertIsNone(node.pending)
        node.process.assert_called_once()

    def test_expired_tf_wait(self):
        node = MagicMock()
        node.get_clock.return_value.now.return_value.nanoseconds = 3_000_000_000
        node.pending = 2_749_999_999, TrackedObjectArray()
        SocialLidar.process(node)
        self.assertIsNone(node.pending)
        node.grid.publish.assert_not_called()

    def test_observations(self):
        def obj(key=1, motion=2, state=1, missed=0):
            return TrackedObject(
                id=key, tracking_state=state, motion_state=motion, missed=missed
            )

        objects = [
            obj(7),
            obj(2, motion=1),
            obj(3, state=0),
            obj(4, state=2),
            obj(5, missed=1),
        ]
        self.assertEqual(list(observations(objects)), ["7"])
        with self.assertRaises(ValueError):
            observations([obj(), obj()])
        bad = obj()
        bad.position.x = float("nan")
        with self.assertRaises(ValueError):
            observations([bad])

    def test_history(self):
        history = Histories()
        start = 1_800_000_000_000_000_000
        center = np.zeros(2)
        for i in [0, 1, 3, 4, 5, 6, 7]:
            stamp = start + i * STEP_NS
            ready, warm = history.update(stamp, center, {"8": np.array([0.1 * i, 0])})
            self.assertEqual(bool(warm), i < 7)
        np.testing.assert_allclose(ready["8"][:, 0], np.arange(8) * 0.1)
        with self.assertRaises(ValueError):
            history.update(stamp, center, {})
        for i, x in [(8, 4.0), (11, 4.0)]:
            ready, warm = history.update(
                start + i * STEP_NS, center, {"8": np.array([x, 0])}
            )
            self.assertFalse(ready)
            self.assertEqual(len(history.samples["8"]), 1)

    def test_limit_and_missing(self):
        h = Histories()
        points = {str(i): np.array([i, 0]) for i in reversed(range(15))}
        _, warm = h.update(STEP_NS, np.zeros(2), points)
        self.assertEqual(list(warm), [str(i) for i in range(12)])
        self.assertEqual(h.update(2 * STEP_NS, np.zeros(2), {}), ({}, {}))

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


if __name__ == "__main__":
    unittest.main()
