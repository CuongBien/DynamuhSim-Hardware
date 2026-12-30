#!/usr/bin/env python3
"""Scores of eth_benchmark.py on cases whose answer is known by hand. Needs no data and no network."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/ablation"))
import eth_benchmark as e  # noqa: E402


def paths(*starts, v=(0.4, 0.0), steps=12):
    return np.array([np.add(s, np.outer(np.arange(1, steps + 1), v)) for s in starts], float)


def forecast(few, sigma=0.1):
    mean = few.mean(0)
    return mean, few, few, np.broadcast_to(np.eye(2) * sigma**2, (*mean.shape, 2))


class Scores(unittest.TestCase):
    def test_joint_error_needs_one_sample_that_is_right_for_everybody(self):
        truth = paths((0, 0), (0, 5))
        off = np.array([0.0, 1.0])
        few = np.stack([truth + np.array([off * 0, off])[:, None], truth + np.array([off, off * 0])[:, None]] * 10)  # each sample misses one of the two
        s = e.score(forecast(few), truth)
        np.testing.assert_allclose(s["minADE20"], 0, atol=1e-12)
        np.testing.assert_allclose(s["JADE20"], 0.5)
        np.testing.assert_allclose(s["JFDE20"], 0.5)
        np.testing.assert_allclose(s["ADE"], 0.5)

    def test_final_error_and_misses(self):
        truth = paths((0, 0))
        few = np.repeat((truth * [1, 1] + np.linspace(0, 2.2, 12)[None, :, None] * [0, 1])[None], 20, 0)
        s = e.score(forecast(few), truth)
        self.assertAlmostEqual(s["FDE"][0], 2.2)
        self.assertAlmostEqual(s["ADE"][0], 1.1)
        self.assertTrue(s["miss_2m"][0])

    def test_people_who_walk_through_each_other(self):
        ahead, back = paths((0, 0)), paths((4.8, 0.1), v=(-0.4, 0.0))
        crossing, apart = np.concatenate([ahead, back]), np.concatenate([ahead, back + [0, 2.0]])
        np.testing.assert_allclose(e.meets(np.stack([crossing, apart])), 0.5)
        np.testing.assert_allclose(e.meets(ahead[None]), 0)

    def test_the_80_percent_region(self):
        truth = paths((0, 0))
        inside, outside = 0.1 * np.sqrt(e.CHI80) * np.array([0.99, 1.01])
        for off, expected in ((inside, 1), (outside, 0)):
            few = np.repeat((truth + [0, off])[None], 20, 0)
            np.testing.assert_allclose(e.score(forecast(few), truth)["inside_80"], expected)

    def test_likelihood_prefers_the_right_place(self):
        truth, rng = paths((0, 0)), np.random.default_rng(0)
        near, far = (truth + off + rng.normal(0, 0.2, (200, 1, 12, 2)) for off in (0, 1.0))
        true_value = np.log(2 * np.pi * 0.2**2)  # at the centre of the Gaussian the samples come from
        self.assertAlmostEqual(e.likelihood(near, truth)[0], true_value, delta=0.35)
        self.assertGreater(e.likelihood(far, truth)[0], true_value + 3)

    def test_windows_hold_only_people_seen_all_the_time(self):
        table = np.array([[6 * f, p, 0.1 * f, p] for f in range(22) for p in (1, 2) if p == 1 or f >= 2])
        found = e.windows(table)
        self.assertEqual([ids for _, ids, _ in found], [[1], [1], [1, 2]])
        self.assertAlmostEqual(found[1][0], 0.4)
        self.assertEqual(found[2][2].shape, (2, 20, 2))

    def test_nothing_from_the_future_reaches_the_network(self):
        h = np.random.default_rng(0).normal(size=(3, 8, 2))
        np.testing.assert_allclose(e.fine(h)[:, -1], h[:, -1])
        np.testing.assert_allclose(e.fine(h)[:, 3], h[:, 6])  # 0.4 s ago


class Drives(unittest.TestCase):
    def row(self, person, v=0.5, hits=0):
        n = 200
        pose = np.column_stack([np.arange(n) * v * e.world.DT, np.zeros((n, 2))])
        people = np.repeat(np.array(person, float)[None, None], n, 0)
        return {"log": {"pose": pose, "people": people, "speed": np.tile([v, 0.0, 0.0], (n, 1)), "gap_person": np.ones((n, 1)), "ms": np.ones(n)},
                "hits_person": hits, "hits_wall": 0, "arrived": 10.0, "limit": 45.0}

    def test_time_to_collision(self):
        in_the_way, aside = e.judge(self.row((8.0, 0.0))), e.judge(self.row((8.0, 1.0)))
        last = 199 * 0.5 * e.world.DT
        self.assertAlmostEqual(in_the_way["TTC_min_s"], (8.0 - last - 0.38) / 0.5, places=6)
        self.assertEqual(aside["TTC_min_s"], 10.0)
        self.assertAlmostEqual(aside["nearest_m"], np.hypot(8.0 - last, 1.0))

    def test_success_and_spl(self):
        good, bad = e.judge(self.row((50, 0))), e.judge(self.row((50, 0), hits=1))
        self.assertTrue(good["success"])
        self.assertEqual(good["SPL"], 1.0)
        self.assertFalse(bad["success"])
        self.assertEqual(bad["SPL"], 0.0)


if __name__ == "__main__":
    unittest.main()
