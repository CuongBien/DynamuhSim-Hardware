"""IMM filter, its per-person state, the tracker feeding it and the tuning script. NumPy only: no ROS, ONNX or GPU.

Every trajectory here is synthetic. Passing says the filter is correct, not that it predicts real people well.
"""

import dataclasses
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG / "scripts"), str(PKG / "tools")]
import forecast_eval
import tracking
import tune_imm
from imm_core import CT, CV, Config, Imm, turn_terms
from stgcnn_core import PROFILES, STEP_NS, ConstantVelocity, forecast
from tracking import FusedHistories, FusedPerson, Tracker

FILE = PKG / "config/imm.yaml"
SECOND = 10**9


# Fixed here, so tuning config/imm.yaml for real people cannot break the tests of the filter.
TESTED = Config(raw_std_m=.05, fused_covariance_scale=1.0, cv_accel_psd=.1, ct_accel_psd=.5, turn_rate_std_radps=1.7,
                turn_time_constant_s=1.4, cv_mean_time_s=3.0, ct_mean_time_s=.6, init_ct_probability=.2,
                init_velocity_std_mps=1.2, max_speed_mps=3.0, max_turn_rate_radps=3.0, max_gap_s=.5, min_probability=.001)


def config(**changes):
    return dataclasses.replace(TESTED, **changes)


class Measured:
    """Stand-in for a tracker: the real measurements of one frame and the IDs it still keeps."""

    filtered = False

    def __init__(self):
        self.measurements, self.known = [], set()

    def frame(self, *rows):
        self.measurements = [(key, int(round(t * SECOND)), np.asarray(xy, float), r) for key, t, xy, r in rows]
        self.known = self.known | {row[0] for row in rows}
        return self


def walk(kind, t, speed=1.0):
    """Position at t. Turns of 90 degrees take 0.8 s from t = 2 s, stops are immediate."""
    if kind == "straight":
        return np.array([speed * t, 0.0])
    if kind == "stop":
        return np.array([speed * min(t, 2.0), 0.0])
    side, rate = (1 if kind == "left" else -1), np.pi / 2 / .8
    s = np.clip(t - 2.0, 0, .8)
    bend = speed / rate * np.array([np.sin(rate * s), 1 - np.cos(rate * s)])
    xy = np.array([speed * min(t, 2.0), 0.0]) + bend + [0, speed * max(t - 2.8, 0)]
    return xy * [1, side]


def follow(kind, until, *, sigma=0.0, seed=0, rate=15, skip=(), jitter=0.0, **changes):
    """Filter one person up to a time. Returns the model, its tracker stand-in and the time of the last frame."""
    imm, source, rng = Imm(config(**changes)), Measured(), np.random.default_rng(seed)
    for k in range(int(until * rate) + 1):
        t = k / rate + rng.uniform(-jitter, jitter) + .1
        if skip and skip[0] <= t < skip[1]:
            continue
        r = None if sigma == 0 else np.eye(2) * sigma**2
        imm.observe(source.frame(("1", t, walk(kind, t) + rng.normal(0, sigma, 2), r)))
        last = t
    return imm, source, last


def ahead(imm, t, keys=("1",)):
    return imm.people(list(keys), None, int(round(t * SECOND)))


def truth(kind, t):
    return np.array([walk(kind, t + .1 * k) for k in range(1, 13)])


def smallest_eigenvalue(p):
    return np.linalg.eigvalsh(p).min()


class FilterTests(unittest.TestCase):
    def test_turn_terms_are_smooth_through_a_zero_turn_rate(self):
        # sin(a)/a, (1 - cos(a))/a and their derivatives, against high-order series and direct formulas.
        for angle in (0, 1e-300, 1e-12, -1e-9, 1e-5, -1e-3, 9.99e-3, 1.001e-2, .3, -2.0):
            a, b, da, db = (float(v) for v in turn_terms(np.array(angle)))
            if abs(angle) < .02:
                expected = (1 - angle**2 / 6 + angle**4 / 120, angle / 2 - angle**3 / 24,
                            -angle / 3 + angle**3 / 30, .5 - angle**2 / 8 + angle**4 / 144)
            else:
                s, c = np.sin(angle), np.cos(angle)
                expected = (s / angle, (1 - c) / angle, (angle * c - s) / angle**2, (angle * s - 1 + c) / angle**2)
            np.testing.assert_allclose((a, b, da, db), expected, rtol=1e-9, atol=1e-13)

    def test_turn_jacobian_matches_finite_differences(self):
        imm = Imm(config())
        for rate in (0.0, 1e-9, -1e-4, .8, -2.0):
            x, dt = np.array([1.0, 2.0, .9, -.4, rate]), np.array([.07])
            _, f = imm.turn(x[None], dt)
            numeric = np.stack([(imm.turn((x + d)[None], dt)[0] - imm.turn((x - d)[None], dt)[0])[0] / 2e-6
                                for d in np.eye(5) * 1e-6], axis=1)
            np.testing.assert_allclose(f[0], numeric, atol=1e-8)

    def test_a_perfect_circle_is_followed_exactly(self):
        imm = Imm(config(turn_time_constant_s=1e9))
        x = np.array([[0.0, 0.0, 1.0, 0.0, 1.2]])
        for _ in range(12):
            x, _ = imm.turn(x, np.array([.1]))
        np.testing.assert_allclose(x[0, :2], [np.sin(1.44) / 1.2, (1 - np.cos(1.44)) / 1.2], atol=1e-12)

    def test_switching_probabilities_depend_on_time_not_on_the_number_of_frames(self):
        imm = Imm(config())
        once, small = imm.switching(np.array([.3]))[0], imm.switching(np.array([.1]))[0]
        np.testing.assert_allclose(once, small @ small @ small, atol=1e-12)
        np.testing.assert_allclose(once.sum(1), 1)
        np.testing.assert_allclose(imm.switching(np.array([0.0]))[0], np.eye(2), atol=1e-15)

    def test_a_long_step_equals_short_steps_without_measurements(self):
        """A dropped frame must not change the belief: predicting 0.3 s is predicting 0.1 s three times."""
        imm, _, t = follow("left", 2.4, sigma=.05)
        state = imm.batch(["1"])
        once = imm.advance(*state, np.array([.3]))
        for _ in range(3):
            state = imm.advance(*state, np.array([.1]))
        for a, b in zip(once, state):
            np.testing.assert_allclose(a, b, atol=1e-9)

    def test_covariance_stays_symmetric_and_non_negative_under_stress(self):
        rng = np.random.default_rng(4)
        for seed in range(6):
            imm, source, t, xy = Imm(config()), Measured(), .1, np.zeros(2)
            for _ in range(250):
                t += rng.choice([.005, .03, .067, .12, .3, .49])  # irregular frames, some far apart
                xy = xy + rng.normal(0, .25, 2)  # erratic jumps, also beyond the speed limit
                a = rng.normal(0, 1, (2, 2)) * rng.choice([1e-3, .05, .3])
                imm.observe(source.frame(("1", t, xy, a @ a.T + 1e-10 * np.eye(2))))
                mu, x, p = imm.batch(["1"])
                self.assertTrue(np.isfinite(x).all() and np.isfinite(p).all())
                np.testing.assert_array_equal(p, p.swapaxes(-1, -2))
                self.assertGreater(smallest_eigenvalue(p) / np.abs(p).max(), -1e-12)
                self.assertAlmostEqual(mu.sum(), 1)
                self.assertGreater(mu.min(), 0)
            ahead(imm, t)
            np.testing.assert_array_equal(imm.covariance, imm.covariance.swapaxes(-1, -2))
            self.assertGreater(smallest_eigenvalue(imm.covariance), 0)

    def test_speed_and_turn_rate_stay_within_their_limits(self):
        cfg = config(max_speed_mps=1.5, max_turn_rate_radps=1.0)
        imm, source = Imm(cfg), Measured()
        rng = np.random.default_rng(1)
        for k in range(60):
            imm.observe(source.frame(("1", .1 + k * .1, [.4 * k, rng.normal(0, .5)], np.eye(2) * 1e-4)))
            _, x, _ = imm.batch(["1"])
            self.assertLessEqual(np.linalg.norm(x[..., 2:4], axis=-1).max(), 1.5 + 1e-9)
            self.assertLessEqual(np.abs(x[..., 4]).max(), 1.0)
            path = ahead(imm, .1 + k * .1)[0]
            self.assertLessEqual(np.linalg.norm(np.diff(path, axis=0), axis=1).max(), .15 + 1e-6)

    def test_bad_measurements_are_refused_and_leave_the_state_alone(self):
        imm, source, t = follow("straight", 1.5, sigma=.05)
        before = [a.copy() for a in imm.batch(["1"])]
        good = ("2", t + .05, [3, 3], None)
        for bad in (("1", t + .1, [np.nan, 0], None), ("1", t + .1, [0, np.inf], None), ("1", t, [0, 0], None),
                    ("1", t - .1, [0, 0], None)):
            with self.assertRaises(ValueError):
                imm.observe(source.frame(good, bad))
            for a, b in zip(before, imm.batch(["1"])):
                np.testing.assert_array_equal(a, b)
            self.assertNotIn("2", imm.states)
        with self.assertRaises(ValueError):
            ahead(imm, t - .2)
        for bad in (np.zeros((1, 7, 2)), np.zeros((0, 8, 2)), np.full((1, 8, 2), np.nan)):
            with self.assertRaises(ValueError):
                imm(bad)

    def test_unusable_measurement_covariance_falls_back_to_the_configured_noise(self):
        results = []
        for r in (None, np.zeros((2, 2)), np.full((2, 2), np.nan), np.array([[1, 2], [2, 1.0]]), -np.eye(2)):
            imm, source = Imm(config()), Measured()
            for k in range(5):
                imm.observe(source.frame(("1", .1 + .1 * k, [.1 * k, 0], r)))
            results.append(imm.batch(["1"])[2])
        for p in results[1:]:
            np.testing.assert_array_equal(p, results[0])


class MotionTests(unittest.TestCase):
    """Synthetic walks at 1 m/s seen at 15 Hz."""

    def test_straight_walk(self):
        imm, _, t = follow("straight", 3)
        np.testing.assert_allclose(ahead(imm, t)[0], truth("straight", t), atol=.02)
        self.assertGreater(imm.probability[0, CV], .5)

    @staticmethod
    def straight_line_error(kind, t):
        """CV8 on eight perfect points."""
        history = np.array([[walk(kind, t + .1 * k) for k in range(-7, 1)]])
        return np.linalg.norm(ConstantVelocity()(history)[0, -1] - truth(kind, t)[-1])

    def test_left_and_right_turns_mirror_each_other(self):
        paths = {}
        for kind, sign in (("left", 1), ("right", -1)):
            before, _, _ = follow(kind, 1.8)
            # Half way through the turn, then at its end.
            for until, rate, gain, ratio in ((2.5, .8, .1, .75), (2.8, 1.0, .3, .4)):
                imm, _, t = follow(kind, until)
                paths[kind, until] = path = ahead(imm, t)[0]
                self.assertGreater(sign * imm.states["1"].x[CT, 4], rate)
                self.assertGreater(imm.probability[0, CT], before.states["1"].mu[CT] + gain)
                error = np.linalg.norm(path[-1] - truth(kind, t)[-1])
                self.assertLess(error, ratio * self.straight_line_error(kind, t))
        for until in (2.5, 2.8):
            np.testing.assert_allclose(paths["left", until], paths["right", until] * [1, -1], atol=1e-6)

    def test_sudden_stop(self):
        moving, _, t0 = follow("stop", 1.8)
        self.assertGreater(ahead(moving, t0)[0, -1, 0] - walk("stop", t0)[0], 1.0)
        imm, _, t = follow("stop", 2.7)
        np.testing.assert_allclose(ahead(imm, t)[0, -1], walk("stop", 9), atol=.15)

    def test_missing_frames_for_300_ms(self):
        for kind in ("straight", "left"):  # the second person starts to turn just before the gap
            imm, source, t = follow(kind, 2.6, skip=(2.1, 2.4))
            error = np.linalg.norm(ahead(imm, t)[0, -1] - truth(kind, t)[-1])
            self.assertLess(error, .1 if kind == "straight" else .75 * self.straight_line_error(kind, t))
        # Within the gap: the same person keeps a forecast, with growing doubt, and guessing changes nothing.
        imm, source, t = follow("straight", 2.0)
        state = [a.copy() for a in imm.batch(["1"])]
        spread = []
        for wait in (0, .1, .2, .3):
            path = ahead(imm, t + wait)
            np.testing.assert_allclose(path[0, 0], walk("straight", t + wait + .1), atol=.03)
            spread.append(np.trace(imm.covariance[0, 0]))
        self.assertTrue((np.diff(spread) > 0).all())
        for a, b in zip(state, imm.batch(["1"])):
            np.testing.assert_array_equal(a, b)

    def test_noise_of_5_and_10_cm(self):
        for sigma, limit in ((.05, .30), (.10, .45)):
            for kind in ("straight", "stop"):
                errors = []
                for seed in range(40):
                    imm, _, t = follow(kind, 3.2, sigma=sigma, seed=seed, jitter=.01)
                    path = ahead(imm, t)[0]
                    self.assertTrue(np.isfinite(path).all())
                    errors.append(np.linalg.norm(path[-1] - truth(kind, t)[-1]))
                self.assertLess(np.mean(errors), limit, (sigma, kind))

    def test_reported_covariance_grows_with_time_and_noise(self):
        spread = []
        for sigma in (.05, .10):
            imm, _, t = follow("straight", 3, sigma=sigma, seed=2)
            ahead(imm, t)
            traces = np.trace(imm.covariance[0], axis1=1, axis2=2)
            self.assertTrue((np.diff(traces) > 0).all())
            spread.append(traces)
        self.assertTrue((spread[1] > spread[0]).all())

    def test_common_interface_on_eight_points(self):
        self.assertTrue(PROFILES["imm"].predictive)
        imm = Imm(config())
        history = np.array([[walk("straight", .1 * k) for k in range(8)], np.tile([3.0, 4.0], (8, 1))])
        out = imm(history)
        self.assertEqual((out.shape, out.dtype, imm.backend), ((2, 12, 2), np.float32, "cpu"))
        np.testing.assert_allclose(out[0], truth("straight", .7), atol=.06)
        np.testing.assert_allclose(out[1], np.tile([3, 4], (12, 1)), atol=1e-5)
        self.assertEqual(imm.states, {}, "calls without IDs keep no state")


class StateTests(unittest.TestCase):
    """Who gets a state, what updates it and when it goes."""

    def test_state_is_created_updated_and_removed_with_the_id(self):
        imm, source = Imm(config()), Measured()
        imm.observe(source.frame(("1", 1.0, [0, 0], None), ("2", 1.0, [5, 0], None)))
        self.assertEqual(set(imm.states), {"1", "2"})
        imm.observe(source.frame(("1", 1.1, [.1, 0], None)))
        self.assertEqual([round(imm.states[k].stamp / 1e8) for k in ("1", "2")], [11, 10])
        source.known = {"2"}
        source.measurements = []
        imm.observe(source)
        self.assertEqual(set(imm.states), {"2"})
        with self.assertRaises(ValueError):
            ahead(imm, 1.2)

    def test_people_do_not_influence_each_other(self):
        alone, source, t = follow("left", 2.5, sigma=.05, seed=3)
        both, pair, rng = Imm(config()), Measured(), np.random.default_rng(3)
        for k in range(int(2.5 * 15) + 1):
            when = k / 15 + rng.uniform(0, 0) + .1
            row = ("1", when, walk("left", when) + rng.normal(0, .05, 2), np.eye(2) * .05**2)
            both.observe(pair.frame(row, ("2", when, [4 - .3 * k, 2], np.eye(2) * .1**2)))
        np.testing.assert_allclose(ahead(both, t, ("2", "1"))[1], ahead(alone, t)[0], atol=1e-5)

    def test_long_absence_starts_over(self):
        imm, source, t = follow("straight", 2)
        imm.observe(source.frame(("1", t + .6, [0, 5], None)))
        self.assertEqual(imm.states["1"].x[:, 2:4].tolist(), [[0, 0], [0, 0]])

    def test_a_new_tracker_never_inherits_states(self):
        """After a clock reset the tracker counts IDs from 1 again."""
        imm, center = Imm(config()), np.zeros(2)
        first = Tracker()
        for k in range(10):
            first.step(SECOND + k * STEP_NS, center, [[.1 * k, 0]])
            imm.observe(first)
        self.assertGreater(imm.states["1"].x[CV, 2], .8)
        second = Tracker()
        second.step(SECOND, center, [[2, 2]])
        imm.observe(second)
        np.testing.assert_allclose(imm.states["1"].x[:, :4], [[2, 2, 0, 0]] * 2)

    def test_tracker_reports_detections_only_never_its_guesses(self):
        for noise in (None, tracking.camera_noise):
            tracker = Tracker(noise=noise)
            imm = Imm(config())
            for k in range(14):
                xy = [] if k in (10, 11, 12) else [[1.5, .1 * k]]
                ready, _ = tracker.step(SECOND + k * STEP_NS, np.zeros(2), xy)
                imm.observe(tracker)
                self.assertEqual([m[0] for m in tracker.measurements], ["1"] * len(xy))
                self.assertEqual(tracker.known, {"1"})
                if k in (10, 11, 12):
                    self.assertEqual((set(ready), tracker.coasting), ({"1"}, 1))  # the history is extrapolated
                    self.assertEqual(imm.states["1"].stamp, SECOND + 9 * STEP_NS)  # the filter is not
                    imm.people(["1"], None, SECOND + k * STEP_NS)
                elif noise:
                    np.testing.assert_allclose(tracker.measurements[0][3], noise(np.array(xy[0])))
            for k in range(14, 20):
                tracker.step(SECOND + k * STEP_NS, np.zeros(2), [])
                imm.observe(tracker)
            self.assertEqual(imm.states, {})

    def test_fused_people_update_once_per_measurement_at_its_own_time(self):
        tracker, imm = FusedHistories(), Imm(config())
        covariance = np.diag([.04, .01, .1, .1])

        def person(t, y, measured):
            return FusedPerson(id=7, xy=(1.5, y), velocity=(0.0, 1.0), covariance=tuple(covariance.ravel()),
                               tracking_state=1, lidar_stamp=measured, camera_stamp=None)
        used = []
        for k in range(12):
            t = SECOND + k * STEP_NS
            measured = t if k < 9 else SECOND + 8 * STEP_NS  # then the fusion only predicts
            tracker.step(t, np.zeros(2), [person(t, .1 * k, measured)])
            imm.observe(tracker)
            used += [(m[0], (m[1] - SECOND) // STEP_NS, round(m[2][1], 6)) for m in tracker.measurements]
        self.assertEqual(used, [("7", k, round(.1 * k, 6)) for k in range(9)])
        self.assertEqual(imm.states["7"].stamp, SECOND + 8 * STEP_NS)

    def test_filtered_positions_are_trusted_less_than_raw_ones(self):
        """The fusion's error is correlated in time. Its covariance would count the same evidence again."""
        spread = {}
        for filtered in (False, True):
            imm, source = Imm(config(fused_covariance_scale=4.0)), Measured()
            source.filtered = filtered
            r = np.eye(2) * .05**2 / (4 if filtered else 1)
            for k in range(20):
                imm.observe(source.frame(("1", .1 + .1 * k, [.1 * k, 0], r)))
            spread[filtered] = imm.batch(["1"])
        for a, b in zip(spread[False], spread[True]):
            np.testing.assert_allclose(a, b)
        self.assertEqual((Tracker.filtered, FusedHistories.filtered), (False, True))

    def test_forecast_uses_the_state_and_reports_uncertainty(self):
        tracker, imm = Tracker(noise=tracking.camera_noise), Imm(config())
        for k in range(30):
            t = SECOND + k * STEP_NS
            ready, warm = tracker.step(t, np.zeros(2), [walk("left", .1 * k)])
            imm.observe(tracker)
        paths, (track,) = forecast(imm, ready, warm, t=t)
        expected = imm.people(["1"], None, t)[0]
        np.testing.assert_allclose(paths[0][1:], expected, atol=1e-6)
        self.assertEqual(set(track["model_probability"]), {"cv", "ct"})
        self.assertAlmostEqual(sum(track["model_probability"].values()), 1, places=5)
        self.assertEqual(np.shape(track["covariance"]), (12, 3))  # xx, xy, yy in m^2
        self.assertIsInstance(track["turn_rate"], float)


class ConfigTests(unittest.TestCase):
    def test_every_parameter_is_in_the_file_and_checked(self):
        values = yaml.safe_load(FILE.read_text())
        self.assertEqual(set(values), {f.name for f in dataclasses.fields(Config)})
        self.assertTrue(all(f.default is dataclasses.MISSING for f in dataclasses.fields(Config)))
        for name in values:
            with self.assertRaisesRegex(ValueError, name):
                Config.load({k: v for k, v in values.items() if k != name})
            for bad in (0, -1, float("nan"), float("inf"), "fast", None, True):
                with self.assertRaisesRegex(ValueError, name):
                    Config.load({**values, name: bad})
        for bad in ({**values, "typo": 1}, None, [1], {**values, "init_ct_probability": 1.0},
                    {**values, "min_probability": .5}):
            with self.assertRaises(ValueError):
                Config.load(bad)
        cfg = Config.load(values)
        self.assertEqual((cfg.max_gap_s, cfg.max_speed_mps), (tracking.MAX_GAP_NS / 1e9, tracking.MAX_SPEED))


class EvaluationTests(unittest.TestCase):
    """The offline tools must feed raw measurements and must not look at anything but the validation split."""

    header = "recording,person,stamp_ns,x,y,split\n"

    def csv(self, folder, splits, offset=0.0):
        rows = [self.header]
        for name, split in splits.items():
            rng = np.random.default_rng(sum(map(ord, name)))
            for k in range(60):
                x, y = walk("left" if name[-1] in "13" else "straight", k / 15) + rng.normal(0, .05, 2)
                far = offset * k if split == "test" else 0
                rows.append(f"{name},1,{SECOND + round(k / 15 * SECOND)},{x + far},{y},{split}\n")
        path = Path(folder) / "raw.csv"
        path.write_text("".join(rows))
        return path

    def test_tuning_never_uses_test_or_training_rows(self):
        splits = {"a1": "val", "a2": "val", "b1": "test", "c1": "train"}
        with tempfile.TemporaryDirectory() as tmp:
            results = []
            for offset in (0.0, 7.0):  # the second file has absurd test tracks
                scenes = forecast_eval.load_csv(self.csv(tmp, splits, offset), "val")
                self.assertEqual({s.name for s in scenes}, {"a1/1", "a2/1"})
                results.append(tune_imm.search(scenes, config(), trials=6, seed=1))
            self.assertEqual(results[0], results[1])
            for split in ("test", "train"):
                run = subprocess.run([sys.executable, str(PKG / "tools/tune_imm.py"), "--data", str(Path(tmp) / "raw.csv"),
                                      "--split", split, "--output", str(Path(tmp) / "out.yaml")], capture_output=True, text=True)
                self.assertNotEqual(run.returncode, 0)
                self.assertFalse((Path(tmp) / "out.yaml").exists())

    def test_data_without_a_clean_split_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.csv(tmp, {"a1": "val"})
            with self.assertRaisesRegex(ValueError, "no rows"):
                forecast_eval.load_csv(path, "test")
            text = path.read_text()
            path.write_text(text + f"a1,2,{SECOND},0,0,test\n")
            with self.assertRaisesRegex(ValueError, "more than one split"):
                forecast_eval.load_csv(path, "val")
            path.write_text(text.replace(",split", ",part"))
            with self.assertRaisesRegex(ValueError, "split"):
                forecast_eval.load_csv(path, "val")
            path.write_text(text + f"a2,1,{SECOND},nan,0,val\n")
            with self.assertRaisesRegex(ValueError, "finite"):
                forecast_eval.load_csv(path, "val")

    def test_tuning_improves_validation_error_and_writes_a_valid_config(self):
        scenes = forecast_eval.synthetic("val", per_kind=3)
        poor = config(cv_accel_psd=30.0, ct_accel_psd=30.0)
        best, before, after = tune_imm.search(scenes, poor, trials=25, seed=0)
        self.assertLess(after, before)
        fixed = set(tune_imm.FIXED)
        self.assertTrue(all(getattr(best, name) == getattr(poor, name) for name in fixed))
        self.assertEqual(Config.load(yaml.safe_load(tune_imm.dump(best, "note"))), best)

    def test_validation_and_test_walks_are_different(self):
        a, b = (forecast_eval.synthetic(split, per_kind=2) for split in ("val", "test"))
        self.assertEqual([s.kind for s in a], [s.kind for s in b])
        for p, q in zip(a, b):
            self.assertFalse(np.allclose(p.truth(2 * SECOND), q.truth(2 * SECOND)))

    def test_batched_replay_equals_the_live_order_of_calls(self):
        """Tuning runs many people at once. It must give what the node computes for each of them."""
        scenes = forecast_eval.synthetic("val", per_kind=1)
        windows = forecast_eval.replay(scenes)
        batched = forecast_eval.predict_imm(Imm(config()), windows)
        for scene in scenes:
            imm, tracker = Imm(config()), forecast_eval.tracker_for(scene)
            rows = [i for i, w in enumerate(windows.scene) if scenes[w] is scene]
            expected = []
            for t, xy, r in scene.frames:
                ready, _ = forecast_eval.step(tracker, t, xy, r)
                imm.observe(tracker)
                if ready and scene.usable(t):
                    expected.append(imm.people(list(ready), None, t)[0])
            np.testing.assert_allclose(batched[rows], expected, atol=1e-5)


if __name__ == "__main__":
    unittest.main()
