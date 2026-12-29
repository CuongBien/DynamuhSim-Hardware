"""Offline ablation tool. Synthetic data only, no robot and no command to a motor.

MetricTests needs numpy. The other classes need ROS 2 Jazzy with nav2_mppi_controller, git and onnxruntime, see
docs/DANH_GIA_ABLATION.md. They build the code once under ~/.cache/dynamuhsim_ablation.
"""

import argparse
import contextlib
import csv
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG / "tools/ablation"), str(PKG / "tools/dataset")]
import ablation
import common
import live
import manifest
import metrics as m
import report
import synthetic
import thor_magni
import workspace

S = m.SECOND
T0 = 1_800_000_000 * S


def walk(velocity, seconds=4.0, start=(0, 0), hz=30):
    """Reference of somebody whose velocity is velocity(t)."""
    t = np.arange(0, seconds, 1 / hz)
    v = np.array([velocity(x) for x in t], float)
    return m.Reference(T0 + np.round(t * S).astype(np.int64), np.asarray(start) + np.cumsum(v, 0) / hz)


def frames(reference, ids=lambda k: "1", status=lambda k: m.MODEL, bias=(0, 0), n=25, shift=0):
    """Perfect forecasts at 10 Hz plus a constant bias."""
    out = []
    for k in range(5, n):
        t = T0 + k * m.STEP_NS - shift
        path = reference.at(t + np.arange(13) * m.STEP_NS) + bias
        out.append(m.Frame(t, [(ids(k), status(k), path)]))
    return out


def one(reference, n=25):
    times = [T0 + k * m.STEP_NS for k in range(5, n)]
    sight = [m.Frame(t, [("9", m.HOLD, reference.at([t]))]) for t in times]
    return m.Run("r", {"P01": reference}, times).look(sight)


class MetricTests(unittest.TestCase):
    def test_error_is_the_distance_at_each_future_time(self):
        straight = walk(lambda t: (1, 0))
        s = m.score(one(straight), frames(straight, bias=(.03, .04)))
        np.testing.assert_allclose(s.error, .05, atol=1e-6)
        self.assertTrue((s.status == m.MODEL).all())

    def test_an_older_forecast_is_read_at_the_right_time(self):
        straight = walk(lambda t: (1, 0))
        s = m.score(one(straight), frames(straight, shift=40_000_000))
        self.assertLess(np.nanmax(s.error), 1e-3)  # a 4 cm error if the shift were ignored
        gone = m.score(one(straight), frames(straight, n=8))
        self.assertEqual(gone.status[0, -1], m.MISSING)  # older than 0.6 s
        self.assertTrue(np.isnan(gone.error[0, -1]).all())

    def test_motion_groups(self):
        def turning(degrees):
            return lambda t: (np.cos(np.radians(degrees) * (t > 1.4)), np.sin(np.radians(degrees) * (t > 1.4)))
        at = T0 + S
        self.assertEqual(m.motion(walk(lambda t: (1, 0)), at), "straight")
        self.assertEqual(m.motion(walk(turning(60)), at), "turn")
        self.assertEqual(m.motion(walk(turning(-60)), at), "turn")
        self.assertEqual(m.motion(walk(turning(30)), at), "other")
        self.assertEqual(m.motion(walk(lambda t: (t < 1.5, 0)), at), "stop")
        self.assertEqual(m.motion(walk(lambda t: (0, 0)), at), "other")

    def test_reference_holes_and_ends_give_no_window(self):
        whole = walk(lambda t: (1, 0))
        keep = (whole.t < T0 + 2 * S) | (whole.t > T0 + 2.6 * S)
        holed = m.Reference(whole.t[keep], whole.xy[keep])
        self.assertTrue(whole.usable(T0 + S))
        self.assertFalse(holed.usable(T0 + S))
        self.assertFalse(whole.usable(T0 + 3 * S))
        self.assertFalse(whole.usable(T0 + S // 5))

    def test_id_switches(self):
        straight = walk(lambda t: (1, 0))
        run = one(straight)
        self.assertEqual(m.id_switches(m.score(run, frames(straight))), 0)
        self.assertEqual(m.id_switches(m.score(run, frames(straight, ids=lambda k: str(k // 10)))), 2)
        # A person who comes back after more than 2 s may have a new ID.
        self.assertEqual(m.id_switches(m.Scores(None, None, [[(T0, "1"), (T0 + 3 * S, "2")]])), 0)

    def test_two_ids_on_one_person_are_not_switches(self):
        # The fusion sometimes keeps two tracks of one person. Which of them is nearer changes all the time.
        straight = walk(lambda t: (1, 0))
        double = [m.Frame(a.stamp, a.people + b.people) for a, b in zip(
            [m.Frame(f.stamp, [("1", s, p + [0, .1 * (k % 2)]) for _, s, p in f.people]) for k, f in enumerate(frames(straight))],
            frames(straight, ids=lambda k: "2", bias=(0, .05)))]
        self.assertEqual(m.id_switches(m.score(one(straight), double)), 0)
        ended = [f if k < 10 else m.Frame(f.stamp, f.people[1:]) for k, f in enumerate(double)]
        self.assertEqual(m.id_switches(m.score(one(straight), ended)), 1)

    def test_two_people_are_not_swapped(self):
        a, b = walk(lambda t: (1, 0)), walk(lambda t: (1, 0), start=(0, .5))
        run = m.Run("r", {"P01": a, "P02": b}, [T0 + k * m.STEP_NS for k in range(5, 20)])
        both = [m.Frame(x.stamp, y.people + x.people) for x, y in zip(frames(a), frames(b, ids=lambda k: "2"))]
        s = m.score(run, both)
        self.assertEqual([{i for _, i in row} for row in s.ids], [{"1"}, {"2"}])
        self.assertLess(np.nanmax(s.error), 1e-6)

    def test_waiting_time(self):
        straight = walk(lambda t: (1, 0))
        run = one(straight)
        level = lambda k: m.HOLD if k < 8 else m.VELOCITY if k < 12 else m.MODEL
        (first, model), = m.waits(run, m.score(run, frames(straight, status=level)))
        self.assertAlmostEqual(first, .3)
        self.assertAlmostEqual(model, .7)
        self.assertEqual(m.waits(run, m.score(run, frames(straight, status=lambda k: m.HOLD))), [[None, None]])

    def test_jump_ignores_the_motion_itself(self):
        straight = walk(lambda t: (1, 0))
        run, everything = one(straight), np.ones((1, 20), bool)
        self.assertLess(max(m.jumps(run, m.score(run, frames(straight)), everything)), 1e-6)
        flipping = [m.Frame(f.stamp, [(i, s, p + [0, .1 * (k % 2)]) for i, s, p in f.people])
                    for k, f in enumerate(frames(straight))]
        np.testing.assert_allclose(m.jumps(run, m.score(run, flipping), everything), .1, atol=1e-6)

    def test_bootstrap_resamples_runs_not_windows(self):
        rng = np.random.default_rng(0)
        level = rng.normal(0, 1, 12)  # windows of one run are copies of each other
        few = m.Bootstrap(12)(level, np.arange(12))
        many = m.Bootstrap(12)(np.repeat(level, 200), np.repeat(np.arange(12), 200))
        np.testing.assert_allclose(few[:3], many[:3], atol=1e-5)
        self.assertEqual(many[3:], (2400, 12))
        self.assertGreater(many[2] - many[1], .5)
        self.assertEqual(m.Bootstrap(12)([1.0, 2.0], [3, 3])[1:3], (None, None))
        self.assertEqual(m.Bootstrap(12)([], [])[0], None)
        # Interval and value use the same percentile: interpolating gives 1.0 here, outside [0, 0].
        self.assertEqual(m.Bootstrap(2)(([0] * 9 + [10]) * 2, [0] * 10 + [1] * 10, 90)[:3], (0, 0, 0))
        # The weighted percentile agrees with resampling by hand.
        values, run = rng.exponential(size=300), np.repeat(np.arange(12), 25)
        by_hand = [np.percentile(np.concatenate([values[run == r] for r in pick]), 90, method="inverted_cdf")
                   for pick in np.random.default_rng(0).integers(0, 12, (2000, 12))]
        np.testing.assert_allclose(m.Bootstrap(12)(values, run, 90)[1:3], np.percentile(by_hand, [2.5, 97.5]), atol=1e-6)

    def scene(self, person, actions=None, robot_speed=.4, steps=120):
        x = np.arange(steps) * .05 * .4
        alone = np.stack([x, 0 * x, 0 * x], 1)
        robot = np.stack([np.arange(steps) * .05 * robot_speed, 0 * x, 0 * x], 1)
        speed = np.tile([robot_speed, 0, 0], (steps, 1))
        people = np.tile(np.asarray(person, float), (1, steps, 1))
        return alone, robot, speed, np.array(actions or ["KEEP"] * steps), people

    def test_conflicts_missed_and_false_yields(self):
        entry = int(np.ceil((1.5 - .65) / .02))
        early, late = (["KEEP"] * k + ["YIELD"] * (120 - k) for k in (entry - 10, entry + 1))
        blocked = m.scene_scores(*self.scene((1.5, 0)))
        self.assertTrue(blocked["conflict"] and blocked["missed"] and not blocked["false_yield"])
        self.assertFalse(m.scene_scores(*self.scene((1.5, 0), early))["missed"])
        self.assertAlmostEqual(m.scene_scores(*self.scene((1.5, 0), early))["lead_s"], .5, delta=.051)
        self.assertTrue(m.scene_scores(*self.scene((1.5, 0), late))["missed"])
        self.assertTrue(m.scene_scores(*self.scene((1.5, 1.5), early))["false_yield"])
        between = m.scene_scores(*self.scene((1.5, .69), early))
        self.assertFalse(between["conflict"] or between["clear"] or between["false_yield"])

    def test_gap_is_measured_from_the_robot_outline(self):
        # The robot passes a person 0.8 m to its left.
        self.assertAlmostEqual(m.scene_scores(*self.scene((1.5, .8)))["min_gap_m"], .8 - .110 - .30, places=6)
        side = np.array([[0, 0, np.pi / 2]])
        self.assertAlmostEqual(m.clearance(side, np.array([[[0, 1.0]]]))[0, 0], 1 - .1275 - .30, places=6)

    def test_a_collision_needs_a_moving_robot(self):
        # Straight through a person, and the same person walking through a robot that has stopped.
        self.assertTrue(m.scene_scores(*self.scene((1.0, 0)))["collided"])
        alone, robot, speed, actions, people = self.scene((0, 0), robot_speed=0)
        people[0, :, 0] = np.linspace(3, -3, 120)
        still = m.scene_scores(alone, robot, speed, actions, people)
        self.assertLess(still["min_gap_m"], 0)
        self.assertFalse(still["collided"])
        self.assertFalse(m.scene_scores(*self.scene((1.5, .8)))["collided"])

    def test_dropped_frames(self):
        stamps = [k * 40_000_000 for k in range(50)]
        every_second = stamps[::2]
        self.assertEqual(m.dropped(stamps, every_second), (25, 0))  # 40 ms apart: the node leaves these out on purpose
        self.assertEqual(m.dropped(stamps, [s for s in every_second if s != stamps[10]]), (25, 1))
        self.assertEqual(m.dropped(stamps, []), (25, 25))

    def test_gain_is_paired_and_resamples_runs(self):
        rng = np.random.default_rng(0)
        base, run = rng.uniform(10, 40, 300), np.repeat(np.arange(12), 25)
        value, low, high, n, runs = m.Bootstrap(12).gain(.8 * base, base, run)
        np.testing.assert_allclose((value, low, high), 20, atol=1e-4)
        self.assertEqual((n, runs), (300, 12))
        self.assertLess(m.Bootstrap(12).gain(1.1 * base, base, run)[0], 0)
        self.assertEqual(m.Bootstrap(12).gain([], [], [])[0], None)
        self.assertEqual(m.Bootstrap(12).gain([1], [2], [3])[:3], (50, None, None))

    def test_absent_people_do_not_count(self):
        self.assertFalse(m.scene_scores(*self.scene((np.nan, np.nan)))["conflict"])

    def test_jerk_and_stops(self):
        alone, robot, speed, actions, people = self.scene((9, 9))
        self.assertEqual(m.scene_scores(alone, robot, speed, actions, people)["jerk_mps3"], 0)
        t = np.arange(120) * .05
        speed[:, 0] = .5 * t**2  # constant jerk of 1 m/s3
        self.assertAlmostEqual(m.scene_scores(alone, robot, speed, actions, people)["jerk_mps3"], 1, places=6)
        speed[:, 0] = np.r_[np.full(30, .4), np.full(30, .02), np.full(10, .07), np.full(10, 0), np.full(20, .3), np.zeros(20)]
        self.assertEqual(m.scene_scores(alone, robot, speed, actions, people)["stops"], 2)


class ReportTests(unittest.TestCase):
    def test_scenes_are_counted_without_e0(self):
        rows = [{"configuration": c, "conflict": i < 2, "clear": i == 3} for c in ("V4+", "GST") for i in range(4)]
        self.assertEqual(report.scene_counts(rows), {"all": 4, "conflict": 2, "clear": 1})
        self.assertEqual(report.scene_counts([]), {"all": 0, "conflict": 0, "clear": 0})


class ManifestTests(unittest.TestCase):
    """No ROS: folders with the files the manifest tool reads."""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / "chia_tap.yaml").write_text(yaml.safe_dump(synthetic.SPLIT))
        for session, person, number, more in (("S01", "P03", 1, {}), ("S01", "P04", 2, {"moving": True}), ("S01", "P03", 3, {}),
                                              ("S02", "P05", 1, {})):
            run = self.root / session / f"{session}_cat_ngang_{person}_{number:02d}"
            (run / "bag").mkdir(parents=True)
            (run / "bag/bag_0.mcap").write_bytes(run.name.encode())
            common.write_json(run / "run.json", {"session": session, "scenario": "cat_ngang", "people": [person], "moving": False,
                                                 "status": "recorded", "code": {"commit": "x"}, **more})
            common.write_json(run / "check.json", {"ok": True, "errors": [], "bag_sha256": common.sha256(*common.bag_files(run))})
            if number != 3:
                (run / "reference.csv").write_text("stamp_ns,person,floor_x,floor_y,x,y,std_m\n")
        self.path = manifest.create(self.root, "v1", allow_incomplete=True)

    def test_validation_is_the_default_and_says_what_it_leaves_out(self):
        self.assertFalse(ablation.arguments(["--manifest", str(self.path)]).final)
        _, chosen, excluded = ablation.choose(self.root, "v1", "val")
        self.assertEqual([r["run"] for r in chosen], ["S01_cat_ngang_P03_01"])
        self.assertEqual({r["run"]: r["reason"] for r in excluded},
                         {"S01_cat_ngang_P04_02": "robot di chuyển khi ghi", "S01_cat_ngang_P03_03": "chưa có vị trí chuẩn"})

    def test_a_changed_bag_stops_only_its_own_split(self):
        (self.root / "S02/S02_cat_ngang_P05_01/bag/bag_0.mcap").write_bytes(b"other")
        ablation.choose(self.root, "v1", "val")
        with self.assertRaisesRegex(ValueError, "S02_cat_ngang_P05_01: bag đã đổi"):
            ablation.choose(self.root, "v1", "test")

    def test_train_and_validation_never_open_the_test_split(self):
        args = ablation.arguments(["--manifest", str(self.path), "--train", "--passes", "3"])
        self.assertEqual((args.train, args.final, args.passes), (True, False, 3))
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            ablation.arguments(["--manifest", str(self.path), "--train", "--final"])

    def test_empty_split_is_an_error(self):
        with self.assertRaisesRegex(ValueError, "không có lượt nào"):
            ablation.choose(self.root, "v1", "train")


class ResumeTests(unittest.TestCase):
    """--work, no ROS and no bag."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.manifest = self.root / "m.json"
        self.manifest.write_text("{}")

    def args(self, **changed):
        return argparse.Namespace(**{"work": self.root / "work", "manifest": self.manifest, "output": None, "data": None, "domain": 60,
                                     "seed": 0, "passes": 3, "final": False, **changed})

    def test_the_same_command_goes_on(self):
        folder = ablation.resume(self.args())
        self.assertEqual(ablation.resume(self.args(output=self.root / "other", domain=70)), folder)

    def test_another_command_is_refused(self):
        ablation.resume(self.args())
        for changed in ({"seed": 1}, {"passes": 1}, {"final": True}):
            with self.assertRaises(ValueError):
                ablation.resume(self.args(**changed))
        self.manifest.write_text('{"runs": []}')
        with self.assertRaises(ValueError):
            ablation.resume(self.args())

    def test_only_a_finished_stage_is_skipped(self):
        half, ran = self.root / "half", []

        def broken():
            half.mkdir()
            raise RuntimeError("killed")

        def whole():
            self.assertFalse(half.exists())  # what the broken attempt left is gone
            ran.append(1)

        with self.assertRaises(RuntimeError):
            ablation.Stages(self.root, lambda text: None)("live", "", broken, clean=[half])
        for _ in range(2):
            ablation.Stages(self.root, lambda text: None)("live", "", whole, clean=[half])
        self.assertEqual(ran, [1])


class ThorMagniTests(unittest.TestCase):
    """Trajectories of the public dataset, before any sensor is simulated. No ROS and no download."""

    def test_a_lost_rigid_body_is_bridged_by_its_markers(self):
        t = np.arange(0, 4, .01)
        truth = np.stack([t, .3 * np.sin(t)], 1)
        marks = truth[:, None] + [[.08, 0], [-.02, .05]]
        marks[150:250, 0] = np.nan  # one marker is hidden as well, so the mean of the others jumps
        centre = truth.copy()
        centre[140:260] = np.nan
        found = thor_magni.whole(centre, marks)
        self.assertTrue(np.isfinite(found).all())
        self.assertLess(np.linalg.norm(found - truth, axis=1)[5:-5].max(), .08)
        marks[150:250] = np.nan  # nobody knows for 1 s: longer than any straight line may cover
        self.assertTrue(np.isnan(thor_magni.whole(centre, marks)[160:240]).all())

    def test_turns_are_found_where_they_happen(self):
        t = np.arange(0, 8, .01)
        velocity = np.where((t < 4)[:, None], [1.0, 0], [0, 1.0])
        flags = thor_magni.turning(np.cumsum(velocity, 0) * .01)
        self.assertTrue(flags[30:39].all())
        self.assertFalse(flags[:25].any() or flags[45:].any())

    def test_the_robot_stands_in_the_room_and_sees_somebody(self):
        rng = np.random.default_rng(1)
        people = np.cumsum(np.full((1, 1600, 2), [.008, 0]), 1) - [6, 0]
        pose = thor_magni.place(rng, people, np.zeros((1, 160), bool))
        for step in (0, 3):
            for value, (low, high) in zip((pose[0] + step * np.cos(pose[2]), pose[1] + step * np.sin(pose[2])), thor_magni.ROOM):
                self.assertTrue(low <= value <= high)
        mine = thor_magni.local(people, pose)
        self.assertGreater(thor_magni.visible(mine).mean(), .3)
        np.testing.assert_allclose(np.linalg.norm(np.diff(mine, axis=1), axis=-1), .008, atol=1e-9)

    def test_a_file_of_the_dataset_is_read_in_metres(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "THOR-Magni_170522_SC1A_R1.csv"
            header = ["Frame", "Time", "DARKO_Robot Centroid_X", *(f"Helmet_3 {c}" for c in ("- 1 X", "- 1 Y", "- 1 Z", "Centroid_X", "Centroid_Y", "Centroid_Z"))]
            lost = {7: "", 8: "N/A"}  # both are in the files
            rows = [[k + 1, k / 100, 5, 1000 + 10 * k, 2000, 1700, lost.get(k, 1000 + 10 * k), lost.get(k, 2000), 1700] for k in range(40)]
            with open(path, "w", newline="") as handle:
                csv.writer(handle).writerows([["BODY_NAMES", "Helmet_3", "DARKO_Robot", ""], header, *rows])
            found = thor_magni.read(path)
        self.assertEqual(list(found), ["Helmet_3"])
        np.testing.assert_allclose(found["Helmet_3"][5:-5], [[1 + .01 * k, 2] for k in range(5, 35)], atol=1e-9)

    def test_no_day_is_in_two_splits(self):
        days = [d for split in thor_magni.DAYS.values() for d in split]
        self.assertEqual((len(days), len(set(days))), (5, 5))


OFF = {"social_fused_ids": False, "social_warm_start": False}


def in_ros(step, folder, setup, **task):
    """One step of replay.py, as the evaluation starts it."""
    workspace.step({"step": step, **task}, Path(folder) / f"{step}.json", setup, 97)


class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.setup, cls.probe, cls.fusion = workspace.build()
        cls.folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.folder.cleanup)
        root = Path(cls.folder.name)
        rows = [r for r in synthetic.names(1) if r["split"] == "val" and r["scenario"] in ("re_vao", "hai_nguoi_cat_nhau")]
        in_ros("synthetic", root, cls.setup, rows=rows, root=str(root), seed=0, fusion=str(cls.fusion))
        (root / "prepared").mkdir()
        in_ros("prepare", root, cls.setup, runs=[str(root / r["session"] / r["run"]) for r in rows], out=str(root / "prepared"),
               conditions=[[0, 0], [10, 30]], seed=0, fusion=str(cls.fusion))
        cls.runs = [str(root / "prepared" / r["run"]) for r in rows]

    def forecast(self, name, scripts=None, conditions=("recorded",), **parameters):
        out = Path(self.folder.name) / f"{name}.pkl"
        in_ros("forecast", self.folder.name, self.setup, scripts=str(scripts or PKG / "scripts"), out=str(out), measure=False,
               parameters={"social_profile": "full52", **parameters}, runs=self.runs, conditions=list(conditions))
        return report.load(out)["runs"]

    def test_e0_is_1678a65(self):
        """The original node, and this branch with both improvements off, give the same numbers."""
        self.same(*(self.forecast(f"full52-{i}", scripts, ("recorded", "10cm-30%"), **switches)
                    for i, (scripts, switches) in enumerate(((workspace.original_scripts(), {}), (None, OFF)))))

    def test_v4_is_9a2e09c(self):
        """The same for V4: with both switches off, dual is the branch it came from."""
        original, switched = (self.forecast(f"dual-{i}", scripts, ("recorded", "10cm-30%"), social_profile="dual", **switches)
                              for i, (scripts, switches) in enumerate(((workspace.original_scripts(workspace.ORIGINAL_V4), {}), (None, OFF))))
        self.same(original, switched)
        self.assertTrue(any(f["sent"] for run in original.values() for f in run["frames"]))

    def test_v4_plus_changes_the_data_only(self):
        """The first 1.2 s of dual are Full52's, so V4+ and E2 differ in what comes after and in the planner."""
        full52, dual = (self.forecast(f"plus-{p}", social_profile=p) for p in ("full52", "dual"))
        for key in full52:
            for x, y in zip(full52[key]["frames"], dual[key]["frames"], strict=True):
                self.assertEqual([p[:2] for p in x["people"]], [p[:2] for p in y["people"]])
                for p, q in zip(x["people"], y["people"]):
                    np.testing.assert_allclose(p[2], q[2], atol=1e-4)
                self.assertEqual({s[0] for s in x["sent"]}, {s[0] for s in y["sent"]})
                self.assertTrue(all(s[5] is None for s in x["sent"]) and all(len(s[5][0]) == 49 for s in y["sent"]))
                self.assertEqual((x["spread"], len(y["spread"][0])), (None, len(y["people"])))

    def same(self, original, switched):
        self.assertEqual(original.keys(), switched.keys())
        for key in original:
            a, b = original[key]["frames"], switched[key]["frames"]
            self.assertGreater(len(a), 80)
            self.assertEqual([f["stamp"] for f in a], [f["stamp"] for f in b])
            for x, y in zip(a, b):
                self.assertEqual([p[:2] for p in x["people"]], [p[:2] for p in y["people"]])
                for p, q in zip(x["people"], y["people"]):
                    np.testing.assert_array_equal(p[2], q[2])
                self.assertEqual([s[2:5] for s in x["sent"]], [s[2:5] for s in y["sent"]])
                for s, t in zip(x["sent"], y["sent"]):  # what only the V4 planner reads
                    self.assertEqual(s[5] is None, t[5] is None)
                    for u, v in zip(s[5] or (), t[5] or ()):
                        np.testing.assert_array_equal(u, v)
                self.assertEqual(x["spread"] is None, y["spread"] is None)
                for u, v in zip(x["spread"] or (), y["spread"] or ()):
                    np.testing.assert_array_equal(u, v)

    def test_fusion_is_repeated_and_disturbed(self):
        for run in map(Path, self.runs):
            head = report.load(run / "head.pkl")
            self.assertTrue(head["synthetic"])
            self.assertEqual(head["repeat"]["missing"], 0)
            self.assertLess(head["repeat"]["p95_m"], 1e-6)
            whole, disturbed = (len(report.load(run / f"{c}.pkl")) for c in ("0cm-0%", "10cm-30%"))
            self.assertAlmostEqual(disturbed / whole, .7, delta=.1)

    def test_history_of_the_reference(self):
        """Everybody at the reference with one ID, so all errors left are those of the model."""
        for folder in map(Path, self.runs):
            head = report.load(folder / "head.pkl")
            exact = self.forecast("exact", conditions=("reference",))[f"{head['run']}|reference"]["frames"]
            truth, late = [m.Reference(*rows) for rows in head["reference"].values()], []
            for f in exact:
                self.assertLessEqual({p[0] for p in f["people"]}, {"1", "2"})
                late += [np.linalg.norm(p[2][0] - truth[int(p[0]) - 1].at(f["stamp"])[0]) for p in f["people"]]
            self.assertGreater(len(late), 100)
            self.assertLess(max(late), 1e-3)

    def test_stateful_model_forgets_the_run_before(self):
        together = self.forecast("imm", social_profile="imm")
        last, self.runs = self.runs, self.runs[-1:]
        try:
            alone = self.forecast("imm-alone", social_profile="imm")
        finally:
            self.runs = last
        for key, run in alone.items():
            for x, y in zip(run["frames"], together[key]["frames"], strict=True):
                for p, q in zip(x["people"], y["people"], strict=True):
                    np.testing.assert_array_equal(p[2], q[2])


class PipelineTests(unittest.TestCase):
    """The whole command on two short synthetic runs per split, with fewer disturbances."""

    def test_one_command(self):
        grid = ablation.NOISE_CM, ablation.LOSS_PERCENT
        ablation.NOISE_CM, ablation.LOSS_PERCENT = (0, 10), (0,)
        names = synthetic.names
        synthetic.names = lambda n: [r for r in names(n) if r["scenario"] in ("cat_ngang", "dung_giua_duong")]
        try:
            with tempfile.TemporaryDirectory() as folder:
                work, output = Path(folder) / "work", Path(folder) / "result"
                work.mkdir()
                args = ablation.arguments(["--synthetic", "1", "--final", "--workers", "4", "--domain", "90", "--output", str(output)])
                ablation.evaluate(args, work)
                text, result = (output / "report.md").read_text(), json.loads((output / "results.json").read_text())
                with open(output / "metrics.csv", newline="") as handle:
                    rows = list(csv.DictReader(handle))
                with open(output / "scenes.csv", newline="") as handle:
                    scenes = list(csv.DictReader(handle))
                with self.assertRaisesRegex(ValueError, "không ghi đè"):
                    again = Path(folder) / "again"
                    again.mkdir()
                    ablation.evaluate(args, again)
        finally:
            (ablation.NOISE_CM, ablation.LOSS_PERCENT), synthetic.names = grid, names
        self.assertIn("DỮ LIỆU TỔNG HỢP", text.splitlines()[0])
        self.assertIn("Tập: **TEST**", text)
        self.assertEqual({(r["data"], r["split"]) for r in rows + scenes}, {("TONG_HOP", "test")})
        self.assertTrue(all(r.startswith("S02_") for r in result["runs"]))
        self.assertEqual(result["code"]["commit"], workspace.git("rev-parse", "HEAD", text=True).strip())
        self.assertEqual({n: c["sha256"] for n, c in result["configurations"].items() if n in ("E0", "M0", "M1")}, {
            "E0": "365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced", "M0": None,
            "M1": "a73ef3e2cb5625090d8d5c0de4145ddc4bb7e489354a69d76980ea7818c0c15b"})
        # Every configuration is scored on the same windows, in every group, set and condition.
        same = {}
        for r in result["metrics"]:
            if r["table"] == "forecast" or r["table"] == "robustness" and r["measure"] == "ADE":
                same.setdefault((r["table"], r["condition"], r["group"], r["windows"], r["measure"]), []).append(r["n"])
        self.assertTrue(all(len(set(n)) == 1 for n in same.values()))
        self.assertEqual({len(n) for k, n in same.items() if k[0] == "forecast"}, {len(ablation.CONFIGURATIONS)})
        self.assertEqual({len(n) for k, n in same.items() if k[0] == "robustness"}, {len(ablation.ROBUST)})
        self.assertEqual({r["configuration"] for r in scenes}, set(ablation.CONFIGURATIONS))
        self.assertGreater(result["scenes"]["conflict"], 0)
        self.assertNotIn("Dao động giữa", text)  # one pass only
        for title in ("Chênh lệch theo cặp", "Không có dự báo", "Theo dõi", "Thời gian và bộ nhớ", "Vòng kín", "Độ bền", "Định nghĩa"):
            self.assertIn(title, text)


class LiveTests(unittest.TestCase):
    """Bags played with --clock through the robot's tracker and fusion. Needs the workspace of setup_social.sh."""

    @classmethod
    def setUpClass(cls):
        try:
            live.workspace_of(PKG.parent / "dynamuhsim_perception")
        except ValueError as error:
            raise unittest.SkipTest(str(error)) from None

    def test_a_workspace_of_other_code_is_refused(self):
        with self.assertRaisesRegex(ValueError, "không phải repo này"):
            live.workspace_of(PKG)
        before = os.environ.get("DYNAMUHSIM_WS")
        os.environ["DYNAMUHSIM_WS"] = "/nowhere"
        try:
            with self.assertRaisesRegex(ValueError, "setup_social.sh"):
                live.workspace_of(PKG.parent / "dynamuhsim_perception")
        finally:
            os.environ.pop("DYNAMUHSIM_WS") if before is None else os.environ.update(DYNAMUHSIM_WS=before)

    def test_two_passes_on_train_and_validation(self):
        saved = ablation.NOISE_CM, ablation.LOSS_PERCENT, synthetic.names, synthetic.SESSION
        ablation.NOISE_CM, ablation.LOSS_PERCENT, synthetic.SESSION = (0,), (0,), {"train": "S01", "val": "S02"}
        synthetic.names = lambda n: [r for r in saved[2](n) if r["scenario"] == "re_vao"]
        try:
            with tempfile.TemporaryDirectory() as folder:
                work, output = Path(folder) / "work", Path(folder) / "result"
                work.mkdir()
                ablation.evaluate(ablation.arguments(["--synthetic", "1", "--train", "--passes", "2", "--workers", "3", "--domain", "80",
                                                      "--output", str(output)]), work)
                text, result = (output / "report.md").read_text(), json.loads((output / "results.json").read_text())
                with open(output / "scenes.csv", newline="") as handle:
                    scenes = list(csv.DictReader(handle))
        finally:
            ablation.NOISE_CM, ablation.LOSS_PERCENT, synthetic.names, synthetic.SESSION = saved
        self.assertIn("Tập: **train + validation**, 2 lượt", text)
        self.assertIn("Dao động giữa 2 lần phát lại", text)
        self.assertEqual((result["split"], len(result["runs"])), ("train+val", 2))
        self.assertEqual({r["run"][-2:] for r in scenes}, {"~1", "~2"})
        # Passes are more windows of the same runs, never more runs.
        self.assertLessEqual(max(r["runs"] for r in result["metrics"]), 2)
        self.assertLess(result["live"]["fusion_lost_percent"], 5)
        rows = {(r["configuration"], r["condition"], r["group"], r["measure"]): r for r in result["metrics"] if r["table"] in ("repeat", "forecast")
                and r["windows"] in ("common", "-")}
        for c in ablation.CONFIGURATIONS:
            parts = [rows[c, f"pass {k}", "all", "FDE@1.2"] for k in (1, 2)]
            whole = rows[c, "recorded", "all", "FDE@1.2"]
            self.assertEqual(sum(p["n"] for p in parts), whole["n"])
            self.assertAlmostEqual(sum(p["n"] * p["value"] for p in parts) / whole["n"], whole["value"], places=6)


if __name__ == "__main__":
    unittest.main(verbosity=0)
