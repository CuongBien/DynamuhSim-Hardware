#!/usr/bin/env python3
"""Windows, motions and tracks of thor_benchmark.py on made-up people. Needs no data and no network."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/ablation"))
import thor_benchmark as t  # noqa: E402


def walk(v, seconds=8.0):
    """Positions at 100 Hz with this speed as a function of time."""
    return np.cumsum([np.zeros(2), *(np.asarray(v(k / 100), float) / 100 for k in range(round(seconds * 100)))], 0)


class Thor(unittest.TestCase):
    def test_histories_end_now_and_hold_nothing_later(self):
        x = np.stack([walk(lambda s: (1.0, 0.0))])
        later = x.copy()
        later[:, 281:] += 5.0  # after the last position seen, 2.8 s
        (_, ids, p, near, quarter), (_, _, q, near2, quarter2) = t.windows(0, [7], x)[0], t.windows(0, [7], later)[0]
        self.assertEqual(ids, [7])
        self.assertEqual((p.shape, near.shape, quarter.shape), ((1, 20, 2), (1, 8, 2), (1, 6, 2)))
        for h in (p[:, :8], near, quarter):
            np.testing.assert_allclose(h[0, -1], [2.8, 0])
        np.testing.assert_allclose(near[0, 0], [2.1, 0])
        np.testing.assert_allclose(quarter[0, 0], [1.55, 0])
        for a, b in ((p[:, :8], q[:, :8]), (near, near2), (quarter, quarter2)):
            np.testing.assert_array_equal(a, b)
        np.testing.assert_allclose(q[:, 8:] - p[:, 8:], 5.0)

    def test_somebody_with_a_hole_is_left_out_only_there(self):
        x = np.stack([walk(lambda s: (1.0, 0.0), 12), walk(lambda s: (0.0, 1.0), 12)])
        x[1, 100:103] = np.nan  # not on a step of 0.4 s, so only the finer histories miss it
        found = t.windows(3, [1, 2], x)
        self.assertEqual({w[0] for w in found}, {90.0})
        self.assertTrue(all(1 in w[1] for w in found))
        x[1, 400] = np.nan
        self.assertEqual([len(w[1]) for w in t.windows(3, [1, 2], x)], [1] * 11 + [2])  # the last one begins after it

    def test_motions(self):
        turn = lambda s: (1.0, 0.0) if s < 4 else (0.0, 1.0)  # noqa: E731
        x = np.stack([walk(lambda s: (1.0, 0.0)), walk(turn), walk(lambda s: (1.0 * (s < 4), 0.0)), walk(lambda s: (0.0, 0.0))])
        p = t.windows(0, [1, 2, 3, 4], x)[0][2]
        self.assertEqual([t.MOTIONS[i] for i in t.motion(p)], ["straight", "turn", "stop", "other"])

    def test_mixed_up_helmets_are_found(self):
        a, b = walk(lambda s: (1.0, 0.0))[:761:40], walk(lambda s: (1.0, 0.0))[:761:40] + [0, 1.0]
        self.assertTrue(t.believable(np.stack([a, b])))
        self.assertTrue(t.believable(a[None]))
        b[7] = a[7] + [0, 0.1]
        self.assertFalse(t.believable(np.stack([a, b])))
        b[7] = a[7] + [0, 3.0]  # a jump of 2 m
        self.assertFalse(t.believable(np.stack([a, b])))

    def test_somebody_out_of_sight_leaves_the_scene(self):
        x = np.stack([walk(lambda s: (1.0, 0.0), 10)])
        x[0, 300:350] = np.nan  # half a second is bridged
        self.assertEqual(len(t.recorded(x)), 1)
        x[0, 300:500] = np.nan
        first, second = t.recorded(x)
        self.assertAlmostEqual(first[0][-1], 2.9)
        self.assertAlmostEqual(second[0][0], 5.0)
        person = t.bench.Recorded(*first)
        person.step(4.0, None, [], None)
        self.assertLess(person.xy[0], -40)


if __name__ == "__main__":
    unittest.main()
