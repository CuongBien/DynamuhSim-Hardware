"""Checks tools/calibrate_jmid.py on made-up people whose error is known. No dataset and no PyTorch needed."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import calibrate_jmid as c


def people(n, error, growth, seed=0):
    """The truth is one of the 20 scenarios plus an error of error + growth * t."""
    rng = np.random.default_rng(seed)
    start = rng.uniform(-3, 3, (n, 1, 1, 2)) + np.repeat(np.arange(n // 2), 2)[:, None, None, None] * [40., 0]
    ends = rng.normal([1.5, 0], .8, (n, 20, 2))
    paths = start + ends[:, :, None] * (np.arange(13) / 12)[:, None]
    truth = paths[np.arange(n), rng.integers(0, 20, n), 1:] + rng.normal(size=(n, 12, 2)) * (error + growth * c.T)[:, None]
    return {"paths": paths, "truth": truth, "session": np.array(["a", "b"] * (n // 2)), "frame": np.repeat(np.arange(n // 2), 2)}


class Calibration(unittest.TestCase):
    def test_the_right_softness_scores_best_and_holds_what_it_promises(self):
        d = people(400, .066, .143)
        right, narrow, wide = (c.measures(d, dict(zip(c.BEFORE, x))) for x in ((.066, .143), (.05, .06), (.2, .5)))
        self.assertGreater(right["log"], narrow["log"])
        self.assertGreater(right["log"], wide["log"])
        np.testing.assert_allclose(right["cover80"], 80, atol=9)
        self.assertLess(narrow["cover80"].min(), 65)
        self.assertGreater(wide["cover80"].max(), 90)
        self.assertLess(right["miscoverage"], min(narrow["miscoverage"], wide["miscoverage"]))
        np.testing.assert_array_equal(right["cm"], narrow["cm"])  # the forecast itself does not change

    def test_the_fit_finds_it(self):
        try:
            import torch  # noqa: F401
        except ImportError:
            self.skipTest("needs PyTorch")
        found = c.fit(people(400, .066, .143))
        self.assertAlmostEqual(found["scenario_error"], .066, delta=.02)
        self.assertAlmostEqual(found["scenario_error_growth"], .143, delta=.02)

    def test_missing_truth_does_not_count(self):
        d = people(100, .066, .143)
        d["truth"][::3, 8:] = np.nan
        self.assertTrue(np.isfinite(c.measures(d, c.BEFORE)["log"]))


if __name__ == "__main__":
    unittest.main()
