"""Every profile inside the forecast node: 0 to 15 people, bad numbers and lost messages. No ROS graph or hardware.

DYNAMUHSIM_TEST_BACKEND=tensorrt python check_profiles.py     default cpu
"""

from functools import wraps
import unittest
from unittest.mock import MagicMock

import numpy as np

import check_forecast  # also puts scripts/ on the path
from ros_predictor import load_predictor
from stgcnn_core import MAX_TRACKS, PROFILES, SIZE

NAMES = ("full52", "tutr", "imm", "cv8", "full52_robust", "tutr_robust", "dual", "near_far", "jmid", "jmid_risk")
SPEED = 0.8


def every_profile(test):
    """Run a test with a fresh node of each profile."""
    @wraps(test)
    def run(self):
        for name in NAMES:
            with self.subTest(profile=name):
                test(self, name, self.node(name))
    return run


class ProfileTests(unittest.TestCase):
    def setUp(self):
        self.helper = check_forecast.DepthTests()

    def node(self, name):
        node = self.helper.make_node(PROFILES[name])
        node.source, node.humans, node.mode, node.planning = "fused", MagicMock(), "mppi", "predictive"
        node.reset_stream()
        node.tf.lookup_transform.return_value = check_forecast.TransformStamped()
        node.predict = self.predictors[name]
        return node

    @classmethod
    def setUpClass(cls):
        cls.predictors = {}
        for name in NAMES:
            cls.predictors[name] = load_predictor(name)
            cls.addClassCleanup(cls.predictors[name].close)

    def send(self, node, ms, people, ids=None, std=0.1):
        """One message of the fusion. Returns the published grid after checking that every number in it is usable."""
        state = self.helper.send_fused(node, ms, people, ids, std=std)
        grid = node.grid.publish.call_args.args[0]
        self.assertEqual((len(grid.data), grid.step_ns), (13 * SIZE * SIZE, node.profile.step_ns))
        self.assertLessEqual(len(grid.forecasts), MAX_TRACKS)
        for f in grid.forecasts:
            fields = [f.x, f.y, [f.vx, f.vy], f.mean_x, f.mean_y, f.cov_xx, f.cov_xy, f.cov_yy]
            self.assertTrue(all(np.isfinite(v).all() for v in fields))
            self.assertEqual({len(v) for v in fields[3:]}, {49 if node.profile.joint else 0})
            if node.profile.joint:
                cov = np.array([[f.cov_xx, f.cov_xy], [f.cov_xy, f.cov_yy]]).transpose(2, 0, 1)
                self.assertGreater(np.linalg.eigvalsh(cov).min(), 0)
        return grid, state

    @staticmethod
    def crowd(n, ms):
        """n people 0.6 m apart, all walking at SPEED along y, as (x, y, vy, LiDAR age, camera age)."""
        return [(1.0 + 0.6 * (i // 4), -1.5 + 0.6 * (i % 4) + SPEED * ms / 1000, SPEED, 0, -1) for i in range(n)]

    @every_profile
    def test_zero_to_fifteen_people(self, name, node):
        for n in (0, 1, 4, 12, 15, 0):
            node.reset_stream()
            node.last_now = 0
            for ms in range(0, 1500, 100):
                grid, state = self.send(node, ms, self.crowd(n, ms))
                # New people have a reliable velocity here, so everybody has a forecast from the first message on.
                self.assertEqual(len(grid.forecasts), min(n, MAX_TRACKS), (n, ms))
            self.assertEqual(any(grid.data), n > 0)
            self.assertEqual((len(state["tracks"]), state["warming"]), (min(n, MAX_TRACKS), 0))
            worst = 0.0
            for f in grid.forecasts:
                x, y = self.crowd(n, ms)[f.id - 1][:2]
                np.testing.assert_allclose([f.x[0], f.y[0]], [x, y], atol=1e-4)
                worst = max(worst, float(np.hypot(f.x[12] - x, f.y[12] - y - 1.2 * SPEED)))
            # A forecast worse than standing still would be of no use to the planner.
            self.assertLess(worst, 1.2 * SPEED, n)
            if n:
                print(f"{node.predict.backend} {name:6s} {n:2d} people: worst error at 1.2 s {worst:.2f} m", flush=True)

    @every_profile
    def test_bad_numbers_never_reach_the_grid(self, name, node):
        nan, inf = float("nan"), float("inf")
        for ms in range(0, 1500, 100):
            y = -1 + SPEED * ms / 1000
            people = [(2, y, SPEED, 0, -1), (nan, 1, SPEED, 0, -1), (1, inf, SPEED, 0, -1), (1.2, -y, nan, 0, -1), (1.6, 1, inf, 0, -1)]
            grid, state = self.send(node, ms, people)
            self.assertIn(1, [f.id for f in grid.forecasts])
            self.assertFalse({2, 3} & {f.id for f in grid.forecasts})  # nobody without a position
            self.assertEqual(len(state["tracks"]) + state["warming"], 3)  # the others keep their place on the grid
        alone = self.node(name)
        for ms in range(0, 1500, 100):
            clean = [(2, -1 + SPEED * ms / 1000, SPEED, 0, -1)]
            expected, _ = self.send(alone, ms, clean)
            grid, _ = self.send(node, 2000 + ms, [*clean, (nan, nan, nan, 0, -1)])
            self.assertEqual([(f.x.tolist(), f.y.tolist()) for f in grid.forecasts], [(f.x.tolist(), f.y.tolist()) for f in expected.forecasts])
        for std in (nan, inf):
            node.reset_stream()
            node.last_now = 0
            for ms in range(0, 1500, 100):
                grid, _ = self.send(node, 4000 + ms, self.crowd(4, ms), std=std)
            self.assertEqual(len(grid.forecasts), 4)

    @every_profile
    def test_lost_messages(self, name, node):
        rng, ids = np.random.default_rng(5), [31, 32, 33, 34]
        for ms in range(0, 3000, 100):  # three in ten messages lost, never two seconds of history at 100 ms
            if ms and rng.random() < .3:
                continue
            grid, state = self.send(node, ms, self.crowd(4, ms), ids)
        self.assertEqual(sorted(f.id for f in grid.forecasts), ids)
        self.assertEqual(state["warming"], 0)
        grid, state = self.send(node, ms + 400, self.crowd(4, ms + 400), ids)  # a hole shorter than 0.5 s
        self.assertEqual((sorted(f.id for f in grid.forecasts), state["warming"]), (ids, 0))
        grid, state = self.send(node, ms + 1300, self.crowd(4, ms + 1300), ids)  # longer: histories start again
        self.assertEqual((sorted(f.id for f in grid.forecasts), len(state["tracks"]), state["warming"]), (ids, 0, 4))

    @every_profile
    def test_people_the_sensors_lost(self, name, node):
        for ms in range(0, 2200, 100):
            age = max(0, ms - 1200) / 1000  # the fusion keeps reporting them for a while
            grid, state = self.send(node, ms, [(2, -1 + SPEED * ms / 1000, SPEED, age, -1)])
            self.assertEqual(len(grid.forecasts), int(age <= .5), age)
        self.assertFalse(any(grid.data))

    @every_profile
    def test_old_and_repeated_messages(self, name, node):
        for ms in range(0, 900, 100):
            self.send(node, ms, self.crowd(1, ms))
        self.helper.send_fused(node, ms, self.crowd(1, ms), must_publish=False)
        node.grid.publish.assert_not_called()
        node.get_clock().now().nanoseconds += 10**9
        late = check_forecast.FusedObjectArray(header=check_forecast.Header(frame_id="odom"))
        late.header.stamp.sec, late.header.stamp.nanosec = divmod(10**9 + (ms + 100) * 10**6, 10**9)
        node.receive(late)
        node.grid.publish.assert_not_called()
        self.assertEqual(node.rejected, 2)


if __name__ == "__main__":
    import os
    os.environ["DYNAMUHSIM_SOCIAL_BACKEND"] = check_forecast.TEST_BACKEND
    unittest.main()
