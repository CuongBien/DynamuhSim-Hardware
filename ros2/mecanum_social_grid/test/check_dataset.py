"""Pedestrian dataset tools: record, check, reference and manifest. Synthetic data only, no robot.

Run in a sourced ROS environment with this workspace. LiveTests start a private ROS graph on an unused domain.
"""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import cv2
import numpy as np
import yaml

DATASET = Path(__file__).resolve().parents[1] / "tools/dataset"
sys.path.insert(0, str(DATASET))
import check
import common
import manifest
import record
import reference

SECOND = 10**9
START = 1_800_000_000 * SECOND
ASKED = {"/tf", "/tf_static", "/scan", "/odom", "/odometry/filtered", "/perception/human_detections",
         "/perception/tracked_objects", "/perception/fused_objects", "/social/tracks", "/social/grid",
         "/social/decision", "/cmd_vel"}
SPLIT = {"train": ["P01", "P02"], "val": ["P03"], "test": ["P04", "P05"]}


def folder(test, split=SPLIT):
    tmp = tempfile.TemporaryDirectory()
    test.addCleanup(tmp.cleanup)
    root = Path(tmp.name)
    (root / "chia_tap.yaml").write_text(yaml.safe_dump(split))
    return root


def stamp(ns):
    from builtin_interfaces.msg import Time
    return Time(sec=int(ns // SECOND), nanosec=int(ns % SECOND))


def transform(ns, parent, child, x=0.0, y=0.0, yaw=0.0):
    from geometry_msgs.msg import TransformStamped
    tf = TransformStamped()
    tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp(ns), parent, child
    tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
    tf.transform.rotation.z, tf.transform.rotation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
    return tf


POLES = [(2.0, 1.0), (3.0, -1.0), (1.5, -0.8), (3.5, 0.6)]
FLOOR_POSE = (1.0, 0.5, np.radians(12))


def scan_message(ns, poles=(), radius=.05):
    """LiDAR 6 cm in front of the base and turned by 180 degrees, as on the robot."""
    from sensor_msgs.msg import LaserScan
    angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    ranges = np.full(720, 7.0)
    x, y, yaw = FLOOR_POSE
    for px, py in poles:
        dx, dy = px - x, py - y
        base = np.array([np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy])
        lx, ly = -(base - [.06, 0])
        distance, bearing = np.hypot(lx, ly), np.arctan2(ly, lx)
        off = (angles - bearing + np.pi) % (2 * np.pi) - np.pi
        hit = np.abs(distance * np.sin(off)) < radius
        hit &= np.cos(off) > 0
        ranges[hit] = distance * np.cos(off[hit]) - np.sqrt(radius**2 - (distance * np.sin(off[hit]))**2)
    msg = LaserScan(angle_min=float(angles[0]), angle_max=float(angles[-1]), angle_increment=float(angles[1] - angles[0]),
                    range_min=.05, range_max=12.0, ranges=ranges.astype(np.float32).tolist())
    msg.header.stamp, msg.header.frame_id = stamp(ns), "laser_frame"
    return msg


def message(topic, ns, move=0.0, people=1, poles=()):
    from dynamuhsim_perception_msgs.msg import (FusedObject, FusedObjectArray, HumanDetection, HumanDetectionArray,
                                                 TrackedObjectArray)
    from geometry_msgs.msg import Twist
    from mecanum_social_grid.msg import SocialDecision, TimedGrid
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    if topic == "/tf":
        return TFMessage(transforms=[transform(ns, "odom", "base_footprint", .3 + move, .1, .2),
                                     transform(ns + SECOND, "map", "odom")])  # AMCL stamps in the future
    if topic == "/tf_static":
        return TFMessage(transforms=[transform(ns, "base_footprint", "base_link"),
                                     transform(ns, "base_link", "laser_frame", .06, 0, np.pi)])
    if topic == "/scan":
        return scan_message(ns, poles)
    if topic == "/social/tracks":
        return String(data=json.dumps({"stamp": ns / SECOND, "social_profile": "full52", "source": "fused",
                                       "backend": "cpu", "fused_ids": True, "warm_start": True, "tracks": []}))
    if topic == "/cmd_vel":
        msg = Twist()
        msg.linear.x = float(move)
        return msg
    msg = {"/odometry/filtered": Odometry, "/odom": Odometry, "/perception/human_detections": HumanDetectionArray,
           "/perception/tracked_objects": TrackedObjectArray, "/perception/fused_objects": FusedObjectArray,
           "/social/grid": TimedGrid, "/social/decision": SocialDecision}[topic]()
    msg.header.stamp, msg.header.frame_id = stamp(ns), "odom"
    if topic == "/perception/human_detections":
        msg.detections = [HumanDetection(class_name="person", has_odom_pose=True)] * people
    if topic == "/perception/fused_objects":
        msg.objects = [FusedObject(id=1, class_id=1, lidar_age_s=0.02, camera_age_s=-1.0)] * people
    return msg


HZ = {"/tf": 50, "/scan": 10, "/odometry/filtered": 50, "/perception/human_detections": 15,
      "/perception/tracked_objects": 10, "/perception/fused_objects": 20, "/social/tracks": 10, "/social/grid": 10}


def write_run(root, name="S01_cat_ngang_P01_01", *, seconds=4, drop=(), gap=None, late=0.0, slow=None, move=0.0,
              extra=(), people=1, poles=(), check_it=True, **meta):
    """A recorded run. gap is (topic, from, to) in seconds, slow is (topic, Hz)."""
    import rosbag2_py
    from rclpy.serialization import serialize_message

    session, *scenario, codes, _ = name.split("_")
    path = root / session / name
    path.mkdir(parents=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    rows = [("/tf_static", START - SECOND, message("/tf_static", START - 100 * SECOND))] if "/tf_static" not in drop else []
    for topic, hz in HZ.items():
        if topic in drop:
            continue
        hz = slow[1] if slow and slow[0] == topic else hz
        for k in range(int(-hz / 2), int((seconds + .5) * hz)):
            at = k / hz
            if gap and gap[0] == topic and gap[1] < at < gap[2]:
                continue
            ns = START + int(at * SECOND)
            age = int((.05 + (late if topic == "/perception/fused_objects" else 0)) * SECOND)
            rows.append((topic, ns, message(topic, ns - age, move * max(at, 0) / seconds, people, poles)))
    rows += [(topic, START + SECOND, msg) for topic, msg in extra]
    kinds = {topic: limit.kind for topic, limit in common.TOPICS.items()}
    for i, topic in enumerate(sorted({t for t, _, _ in rows})):
        kind = kinds.get(topic, "sensor_msgs/msg/Image")
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=topic, type=kind, serialization_format="cdr"))
    for topic, ns, msg in sorted(rows, key=lambda r: r[1]):
        writer.write(topic, serialize_message(msg), ns)
    del writer
    common.write_json(path / "run.json", {
        "run": name, "session": session, "scenario": "_".join(scenario), "status": "recorded", "moving": False,
        "people": [] if codes == "khong-nguoi" else codes.split("-"), "started_ns": START,
        "ended_ns": START + seconds * SECOND, "code": {"commit": "abc"}, **meta})
    if check_it:
        check.check_run(path)
    return path


class InputTests(unittest.TestCase):
    def test_topics_are_the_asked_ones(self):
        self.assertEqual(set(common.TOPICS), ASKED)
        self.assertFalse([t for t, limit in common.TOPICS.items() if "Image" in limit.kind])
        # CommandOwner takes any subscriber there for the ESP32. A recorder must never be one.
        self.assertNotIn("/dynamuhsim/cmd_vel", common.TOPICS)
        self.assertEqual(len([s for s in common.SCENARIOS if s != common.CALIBRATION]), 8)

    def test_only_anonymous_codes_and_the_right_number_of_people(self):
        root = folder(self)
        good = record.arguments(["cat_ngang", "--people", "P01", "--session", "S01", "--runs", "3", "--root", str(root)])
        self.assertEqual((good.scenario, good.people, good.session, good.runs, good.moving),
                         ("cat_ngang", ["P01"], "S01", 3, False))
        for bad in (["cat_ngang", "--people", "Lan"], ["cat_ngang", "--people", "P01", "P02"],
                    ["hai_nguoi_cat_nhau", "--people", "P01"], ["hai_nguoi_cat_nhau", "--people", "P01", "P01"],
                    ["nhay_mua", "--people", "P01"], ["cat_ngang", "--people", "P01", "--runs", "0"]):
            with self.subTest(bad), self.assertRaises(SystemExit), open(os.devnull, "w") as null:
                sys.stderr, old = null, sys.stderr
                try:
                    record.arguments([*bad, "--session", "S01", "--root", str(root)])
                finally:
                    sys.stderr = old

    def test_split_is_fixed_before_recording(self):
        root = folder(self)
        self.assertEqual(common.load_split(root)["P03"], "val")
        self.assertEqual(common.session_split(root, "S01", ["P01", "P02"]), "train")
        with self.assertRaisesRegex(ValueError, "P09"):
            common.session_split(root, "S01", ["P09"])
        with self.assertRaisesRegex(ValueError, "hai tập"):
            common.session_split(root, "S01", ["P01", "P04"])
        write_run(root, check_it=False)
        with self.assertRaisesRegex(ValueError, "S01"):
            common.session_split(root, "S01", ["P04"])  # S01 already has a train person
        self.assertEqual(common.session_split(root, "S02", ["P04"]), "test")
        for split in ({**SPLIT, "test": ["P01"]}, {"train": ["P01"], "val": []}, {**SPLIT, "val": ["Lan"]}):
            with self.assertRaises(ValueError):
                common.load_split(folder(self, split))
        (root / "chia_tap.yaml").unlink()
        with self.assertRaisesRegex(ValueError, "chia_tap.yaml"):
            common.load_split(root)

    def test_runs_continue_the_numbering(self):
        root = folder(self)
        self.assertEqual(record.next_name(root, "S01", "cat_ngang", ["P01"]), "S01_cat_ngang_P01_01")
        write_run(root, "S01_cat_ngang_P01_07", check_it=False)
        self.assertEqual(record.next_name(root, "S01", "cat_ngang", ["P01"]), "S01_cat_ngang_P01_08")
        self.assertEqual(record.next_name(root, "S01", "cat_ngang", ["P02"]), "S01_cat_ngang_P02_01")


class PreflightTests(unittest.TestCase):
    def watch(self, seconds=3, drop=(), extra=(), late=0.0, move=0.0, moving=False):
        watch = common.Watch(START, START + seconds * SECOND)
        watch.add("/tf_static", START, message("/tf_static", START - 100 * SECOND))
        for topic, hz in HZ.items():
            for k in range(seconds * hz):
                if topic not in drop:
                    ns = START + int(k / hz * SECOND)
                    watch.add(topic, ns, message(topic, ns - int((.05 + late) * SECOND), move * k / hz / seconds))
        for topic, msg in extra:
            watch.add(topic, START + SECOND, msg)
        return watch.report(moving)

    def test_a_standing_robot_with_every_sensor_passes(self):
        report = self.watch()
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["silent"], ["/odom", "/social/decision", "/cmd_vel"])
        self.assertAlmostEqual(report["topics"]["/scan"]["hz"], 10, delta=.5)
        self.assertAlmostEqual(report["topics"]["/scan"]["age_p95_s"], .05, places=3)
        self.assertEqual(report["forecaster"]["social_profile"], "full52")
        np.testing.assert_allclose(report["odom_pose"], [.3, .1, .2], atol=1e-6)

    def test_missing_old_or_future_measurements_are_errors(self):
        self.assertIn("/perception/fused_objects", " ".join(self.watch(drop=["/perception/fused_objects"])["errors"]))
        self.assertIn("/tf", " ".join(self.watch(drop=["/tf"])["errors"]))
        self.assertIn("cũ", " ".join(self.watch(late=1.0)["errors"]))
        self.assertIn("đồng hồ", " ".join(self.watch(late=-.5)["errors"]))

    def test_lidar_odometry_replaces_the_ekf(self):
        self.assertTrue(self.watch(drop=["/odometry/filtered"])["errors"])
        rows = [("/odom", message("/odom", START))]
        self.assertFalse([e for e in self.watch(drop=["/odometry/filtered"], extra=rows)["errors"] if "filtered" in e])

    def test_the_robot_must_stand_still_unless_told(self):
        self.assertIn("đứng yên", " ".join(self.watch(move=.2)["errors"]))
        command = [("/cmd_vel", message("/cmd_vel", 0, .1))]
        self.assertIn("/cmd_vel", " ".join(self.watch(extra=command)["errors"]))
        self.assertEqual([e for e in self.watch(extra=[("/cmd_vel", message("/cmd_vel", 0, 0))])["errors"]], [])
        self.assertIn("/social/decision", " ".join(self.watch(move=.2, moving=True)["errors"]))
        self.assertNotIn("đứng yên", " ".join(self.watch(move=.2, moving=True)["errors"]))

    def test_disk_must_hold_the_whole_series(self):
        need = record.disk_needed(runs=4, seconds=20)
        self.assertGreater(need, common.DISK_RESERVE)
        self.assertGreater(record.disk_needed(8, 20), need)

    def test_code_state_keeps_uncommitted_changes(self):
        with tempfile.TemporaryDirectory() as tmp:
            def git(*args):
                subprocess.run(["git", "-C", tmp, "-c", "user.name=t", "-c", "user.email=t@t", *args], check=True,
                               capture_output=True)
            git("init", "-q")
            Path(tmp, "a.py").write_text("one\n")
            git("add", "."), git("commit", "-qm", "first")
            state, diff = record.code_state(tmp)
            self.assertEqual((len(state["commit"]), state["modified"], state["untracked"], diff), (40, [], [], b""))
            Path(tmp, "a.py").write_text("two\n")
            Path(tmp, "b.py").write_text("new\n")
            state, diff = record.code_state(tmp)
            self.assertEqual((state["modified"], state["untracked"]), (["a.py"], ["b.py"]))
            self.assertIn(b"+two", diff)


    def test_running_code_must_be_the_code_named_in_the_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo, installed = Path(tmp, "repo"), Path(tmp, "install")
            repo.mkdir(), installed.mkdir()
            for name in ("node.py", "core.py"):
                (repo / name).write_text(name)
            (installed / "node.py").symlink_to(repo / "node.py")
            (installed / "core.py").write_text("core.py")
            (installed / "extra").write_text("not a script")
            self.assertEqual(record.other_code(repo, installed), [])
            (installed / "core.py").write_text("built from another clone")
            (installed / "gone.py").write_text("only in the other clone")
            self.assertEqual(record.other_code(repo, installed), ["core.py", "gone.py"])


class BagTests(unittest.TestCase):
    def errors(self, **options):
        path = write_run(folder(self), **options)
        report = json.loads((path / "check.json").read_text())
        self.assertEqual(report["ok"], not report["errors"])
        return " ".join(report["errors"]), report

    def test_good_bag(self):
        errors, report = self.errors()
        self.assertEqual(errors, "")
        self.assertAlmostEqual(report["topics"]["/perception/human_detections"]["hz"], 15, delta=.6)
        self.assertLess(report["topics"]["/scan"]["gap_s"], .11)
        self.assertEqual(report["people_seen"], {"camera": 1.0, "fused": 1.0})
        self.assertEqual(len(report["bag_sha256"]), 64)

    def test_missing_topic_gap_and_rate(self):
        self.assertIn("/social/grid", self.errors(drop=["/social/grid"])[0])
        errors, report = self.errors(gap=("/scan", 1.0, 2.0))
        self.assertIn("/scan", errors)
        self.assertAlmostEqual(report["topics"]["/scan"]["gap_s"], 1.0, delta=.11)
        self.assertAlmostEqual(report["topics"]["/scan"]["gap_at_s"], 1.0, delta=.11)
        # A topic that dies before the end has no successor to measure the gap with.
        self.assertIn("/scan", self.errors(gap=("/scan", 3.0, 9.0))[0])
        self.assertIn("Hz", self.errors(slow=("/perception/human_detections", 4))[0])
        self.assertIn("cũ", self.errors(late=1.0)[0])

    def test_robot_moved(self):
        self.assertIn("đứng yên", self.errors(move=.2)[0])

    def test_images_are_refused(self):
        from sensor_msgs.msg import Image
        self.assertIn("hình ảnh", self.errors(extra=[("/camera/camera/color/image_raw", Image())])[0])

    def test_unseen_people_are_a_note_not_a_failure(self):
        """Dropping runs where perception failed would make every model look better."""
        errors, report = self.errors(people=0)
        self.assertEqual(errors, "")
        self.assertIn("không thấy ai", " ".join(report["warnings"]))

    def test_unreadable_bag_is_reported(self):
        path = write_run(folder(self), check_it=False)
        for file in (path / "bag").iterdir():
            file.write_bytes(b"broken")
        self.assertFalse(check.check_run(path)["ok"])


class ReferenceTests(unittest.TestCase):
    def test_clock_markers_give_time_offset_and_drift(self):
        rng = np.random.default_rng(1)
        video = np.arange(0, 600, 1 / 30)
        true = START / SECOND + 40 + video * (1 + 40e-6)
        fast, slow = zip(*(reference.clock_ids(t) for t in true))
        fast = np.array(fast)
        wrong = rng.random(len(fast)) < .02
        fast[wrong] = rng.integers(0, 1000, wrong.sum())
        fit = reference.fit_clock(video, fast, np.array(slow), START)
        np.testing.assert_allclose(fit.ns(video) / SECOND, true, atol=.005)
        self.assertLess(fit.std_s, .04)
        with self.assertRaisesRegex(ValueError, "đồng hồ"):
            reference.fit_clock(video[:5], fast[:5], np.array(slow[:5]), START)

    def test_head_marker_is_moved_to_the_floor_below_it(self):
        camera, height = np.array([1.0, 2.0]), 2.8
        head, tall = np.array([[3.0, 1.0], [1.0, 2.0]]), 1.7
        seen = camera + (head - camera) * height / (height - tall)  # where the ray meets the floor
        np.testing.assert_allclose(reference.below(seen, camera, height, tall), head)

    def test_poses_and_odom(self):
        base = np.array([[1, 0], [2, 1], [0, -1.0]])
        floor = reference.place(FLOOR_POSE, base)
        pose, rms = reference.fit_pose(base, floor)
        np.testing.assert_allclose(pose, FLOOR_POSE, atol=1e-9)
        self.assertLess(rms, 1e-9)
        odom = reference.to_odom(floor, FLOOR_POSE, (.3, .1, .2))
        np.testing.assert_allclose(odom, reference.place((.3, .1, .2), base), atol=1e-9)

    def test_robot_pose_from_raw_scans_of_poles(self):
        root = folder(self)
        run = write_run(root, "S01_hieu_chuan_khong-nguoi_01", poles=POLES, people=0)
        self.assertTrue(json.loads((run / "check.json").read_text())["ok"])
        (root / "S01/san.yaml").write_text(yaml.safe_dump(
            {"poles": [list(p) for p in POLES], "pole_radius_m": .05, "robot_guess": [1.1, .45, 8]}))
        session = reference.robot_pose(run)
        np.testing.assert_allclose(session["robot_floor_pose"], FLOOR_POSE, atol=.012)
        self.assertLess(session["rms_m"], .02)
        self.assertEqual(json.loads((root / "S01/session.json").read_text())["robot_floor_pose"], session["robot_floor_pose"])
        # A second calibration at the end of the session tells how far the robot moved and keeps the first pose.
        first = (root / "S01/session.json").read_bytes()
        self.assertIsNone(session["moved"])
        again = reference.robot_pose(write_run(root, "S01_hieu_chuan_khong-nguoi_02", poles=POLES, people=0))
        np.testing.assert_allclose(again["moved"], [0, 0], atol=1e-6)
        self.assertEqual((root / "S01/session.json").read_bytes(), first)
        (root / "S01/san.yaml").write_text(yaml.safe_dump(
            {"poles": [[2.0, 1.0], [6.0, 5.0], [1.5, -.8]], "pole_radius_m": .05, "robot_guess": [1.1, .45, 8]}))
        with self.assertRaisesRegex(ValueError, "cọc"):
            reference.robot_pose(run)

    def test_marks_are_interpolated_but_never_extrapolated(self):
        marks = {"A": [0, 0], "B": [.5, 0], "C": [1, 0]}
        events = [("P01", "A", 10.0), ("P01", "B", 10.5), ("P01", "C", 11.0), ("P01", "C", 12.0), ("P01", "A", 20.0)]
        t, xy = reference.between_marks(marks, events)["P01"]
        self.assertEqual((t.min(), round(t.max(), 6)), (10.0, 12.0))
        np.testing.assert_allclose(xy[np.isclose(t, 10.3)], [[.3, 0]], atol=1e-9)
        np.testing.assert_allclose(xy[np.isclose(t, 11.6)], [[1, 0]], atol=1e-9)  # stood on C
        with self.assertRaisesRegex(ValueError, "Z"):
            reference.between_marks(marks, [("P01", "Z", 1.0)])

    def test_marks_to_reference(self):
        from unittest.mock import patch
        root = folder(self)
        run = write_run(root)
        common.write_json(root / "S01/session.json", {"robot_floor_pose": FLOOR_POSE, "xy_std_m": .01,
                                                      "yaw_std_rad": .005, "odom_pose": [.3, .1, .9]})
        (root / "S01/san.yaml").write_text(yaml.safe_dump({"marks": {"A": [2, 0], "B": [2.5, 0], "C": [3, 0]}}))
        (root / "events.csv").write_text("person,mark,video_s\nP01,A,6.0\nP01,B,6.5\nP01,C,7.0\n")
        video = np.arange(0, 12, 1 / 30)  # starts 5 s before the run
        clock = np.array([(v, *reference.clock_ids(START / SECOND - 5 + v)) for v in video])
        with patch.object(reference, "read_video", return_value=(clock, {})):
            summary, = reference.marks(root / "v.mp4", root / "events.csv", [run])
        rows = np.genfromtxt(run / "reference.csv", delimiter=",", names=True, dtype=None, encoding=None)
        np.testing.assert_allclose(rows["floor_x"], 2 + (rows["stamp_ns"] - START - SECOND) / SECOND, atol=.02)
        self.assertEqual((summary["method"], len(rows)), ("marks", 11))
        # Little of the run is covered, and the robot turned since its pose was measured. Both must be said.
        self.assertIn("P01", " ".join(summary["warnings"]))
        self.assertIn("hieu_chuan", " ".join(summary["warnings"]))

    def make_video(self, root):
        """Ceiling camera 3 m up, looking slightly aslant. The person carries marker 3 at 1.7 m and walks at 1 m/s."""
        size, fps, focal, centre = (1280, 960), 30, 900, np.array([2.0, 1.0, 3.0])
        tilt = np.radians(7)
        look = np.array([[1, 0, 0], [0, -np.cos(tilt), -np.sin(tilt)], [0, np.sin(tilt), -np.cos(tilt)]])

        def pixels(points):
            q = (np.asarray(points, float) - centre) @ look.T
            return (q[:, :2] / q[:, 2:] * focal + np.array(size) / 2).astype(np.float32)

        def draw(image, marker, xyz, side=.24):
            art = cv2.copyMakeBorder(reference.marker_image(reference.BODY, marker, 120), 20, 20, 20, 20,
                                     cv2.BORDER_CONSTANT, value=255)
            half = side * 160 / 120 / 2
            corners = pixels([[xyz[0] + a * half, xyz[1] + b * half, xyz[2]] for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))])
            h = cv2.getPerspectiveTransform(np.float32([[0, 0], [160, 0], [160, 160], [0, 160]]), corners)
            cv2.warpPerspective(art, h, size, image, cv2.INTER_AREA, cv2.BORDER_TRANSPARENT)

        floor = {10: [.6, 0], 11: [3.4, 0], 12: [3.4, 2.1], 13: [.6, 2.1]}
        checks = {20: {"xy": [2.9, 1.0], "height_m": 0}, 21: {"xy": [2.0, 1.9], "height_m": 1.2}}
        writer = cv2.VideoWriter(str(root / "tran.avi"), cv2.VideoWriter_fourcc(*"MJPG"), fps, size)
        ahead = 1.0  # the video starts before the run
        for k in range(int(6 * fps)):
            t = START / SECOND - ahead + k / fps
            image = np.full((size[1], size[0]), 170, np.uint8)
            for marker, xy in floor.items():
                draw(image, marker, [*xy, 0])
            for marker, row in checks.items():
                draw(image, marker, [*row["xy"], row["height_m"]])
            draw(image, 3, [*self.walk(t - START / SECOND), 1.7])
            clock = cv2.resize(reference.clock_image(t), None, fx=.25, fy=.25, interpolation=cv2.INTER_AREA)
            image[-clock.shape[0]:, 640 - clock.shape[1] // 2:][:, :clock.shape[1]] = clock
            writer.write(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR))
        writer.release()
        (root / "S01/san.yaml").write_text(yaml.safe_dump({
            "floor_markers": floor, "check_markers": checks, "camera_xy": [2.0, 1.0], "camera_height_m": 3.0,
            "people": {"P01": {"marker": 3, "height_m": 1.7}}}))
        return root / "tran.avi"

    @staticmethod
    def walk(t):
        return np.array([1.3 + .3 * t, .95 + .1 * np.sin(t)])

    def test_ceiling_video_to_reference_in_odom(self):
        root = folder(self)
        run = write_run(root)
        video = self.make_video(root)
        with self.assertRaisesRegex(ValueError, "session.json"):
            reference.ceiling(video, [run])
        common.write_json(root / "S01/session.json", {"robot_floor_pose": FLOOR_POSE, "xy_std_m": .01,
                                                      "yaw_std_rad": .005, "odom_pose": [.3, .1, .2]})
        summary, = reference.ceiling(video, [run])
        rows = np.genfromtxt(run / "reference.csv", delimiter=",", names=True, dtype=None, encoding=None)
        self.assertGreater(len(rows), 90)
        self.assertEqual(set(rows["person"]), {"P01"})
        self.assertTrue((rows["stamp_ns"] >= START).all() and (rows["stamp_ns"] <= START + 4 * SECOND).all())
        truth = np.array([self.walk((ns - START) / SECOND) for ns in rows["stamp_ns"]])
        error = np.linalg.norm(np.stack([rows["floor_x"], rows["floor_y"]], 1) - truth, axis=1)
        self.assertLess(np.sqrt((error**2).mean()), .03)
        expected = reference.to_odom(truth, FLOOR_POSE, (.3, .1, .2))
        self.assertLess(np.abs(np.stack([rows["x"], rows["y"]], 1) - expected).max(), .06)
        # The stated uncertainty covers what was measured and more: it also holds the parts this video cannot show.
        self.assertGreater(rows["std_m"].min(), summary["floor_rms_m"])
        self.assertLess(rows["std_m"].max(), .12)
        self.assertGreater(summary["coverage"]["P01"], .9)

    def test_reference_needs_a_raised_check_and_a_standing_robot(self):
        root = folder(self)
        run = write_run(root, moving=True, check_it=False)
        with self.assertRaisesRegex(ValueError, "đứng yên"):
            reference.load_run(run)
        config = {"floor_markers": {1: [0, 0], 2: [1, 0], 3: [1, 1], 4: [0, 1]}, "check_markers": {5: {"xy": [0, 0]}}}
        with self.assertRaisesRegex(ValueError, "height_m"):
            reference.floor_map(config, {})

    def test_perception_output_is_never_read(self):
        text = (DATASET / "reference.py").read_text()
        for topic in ("fused_objects", "tracked_objects", "human_detections", "social/"):
            self.assertNotIn(topic, text)


class ManifestTests(unittest.TestCase):
    def dataset(self):
        root = folder(self)
        for name in ("S01_cat_ngang_P01_01", "S01_hai_nguoi_cat_nhau_P01-P02_01", "S02_cat_ngang_P03_01",
                     "S03_cat_ngang_P04_01"):
            run = write_run(root, name, seconds=3)
            (run / "reference.csv").write_text("stamp_ns\n")
        write_run(root, "S01_hieu_chuan_khong-nguoi_01", people=0, seconds=3)
        write_run(root, "S01_doi_dau_P01_01", drop=["/scan"], seconds=3)
        write_run(root, "S01_doi_dau_P01_02", status="aborted", check_it=False, seconds=3)
        return root

    def test_split_by_person_and_session(self):
        root = self.dataset()
        result = manifest.build(root)
        self.assertEqual({r["run"]: r["split"] for r in result["runs"]},
                         {"S01_cat_ngang_P01_01": "train", "S01_hai_nguoi_cat_nhau_P01-P02_01": "train",
                          "S02_cat_ngang_P03_01": "val", "S03_cat_ngang_P04_01": "test"})
        self.assertEqual({r["run"] for r in result["excluded"]}, {"S01_doi_dau_P01_01", "S01_doi_dau_P01_02"})
        self.assertTrue(all(r["reason"] for r in result["excluded"]))
        self.assertEqual(result, manifest.build(root))
        self.assertEqual(result["counts"]["cat_ngang"], {"train": 1, "val": 1, "test": 1})
        self.assertIn("cat_ngang", " ".join(result["incomplete"]))  # fewer than ten runs

    def test_manifest_is_frozen(self):
        root = self.dataset()
        with self.assertRaisesRegex(ValueError, "10"):
            manifest.create(root, "v1")
        path = manifest.create(root, "v1", allow_incomplete=True)
        self.assertEqual(manifest.verify(root, "v1"), [])
        with self.assertRaisesRegex(ValueError, "đã có"):
            manifest.create(root, "v1", allow_incomplete=True)
        before = path.read_bytes()
        write_run(root, "S01_cat_ngang_P01_02", seconds=3)
        self.assertEqual((manifest.verify(root, "v1"), path.read_bytes()), ([], before))
        (root / "S03/S03_cat_ngang_P04_01/reference.csv").write_text("changed\n")
        (root / "S02/S02_cat_ngang_P03_01/run.json").unlink()
        problems = " ".join(manifest.verify(root, "v1"))
        self.assertIn("S03_cat_ngang_P04_01", problems)
        self.assertIn("S02_cat_ngang_P03_01", problems)
        # One split alone: the evaluation must not open the test runs to score the validation runs.
        self.assertEqual(manifest.verify(root, "v1", "train"), [])
        self.assertEqual([p.split(":")[0] for p in manifest.verify(root, "v1", "val")], ["S02_cat_ngang_P03_01"])

    def test_leaks_are_refused_whatever_the_plan_says(self):
        root = self.dataset()
        write_run(root, "S03_cat_ngang_P01_01", seconds=3)  # a train person inside a test session
        with self.assertRaisesRegex(ValueError, "S03"):
            manifest.build(root)

    def test_bag_changed_after_its_check_is_excluded(self):
        root = self.dataset()
        run = root / "S02/S02_cat_ngang_P03_01"
        with open(next((run / "bag").glob("*.mcap")), "ab") as handle:
            handle.write(b"x")
        self.assertIn("S02_cat_ngang_P03_01", {r["run"] for r in manifest.build(root)["excluded"]})


class LiveTests(unittest.TestCase):
    """The real recorder and ros2 bag, on a graph with stand-in publishers."""

    @classmethod
    def setUpClass(cls):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message

        cls.environment = {"ROS_DOMAIN_ID": str(60 + os.getpid() % 40), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
        os.environ.update(cls.environment)
        rclpy.init()
        cls.node = node = rclpy.create_node("stand_in")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        static = node.create_publisher(get_message("tf2_msgs/msg/TFMessage"), "/tf_static", latched)
        static.publish(message("/tf_static", time.time_ns()))
        cls.muted, cls.motor_subscribers = set(), set()

        def sender(topic, publisher):
            return lambda: topic in cls.muted or publisher.publish(message(topic, time.time_ns() - 30_000_000))
        for topic, hz in HZ.items():
            # The grid is best effort in the real node.
            qos = qos_profile_sensor_data if topic in ("/social/grid", "/scan") else 10
            node.create_timer(1 / hz, sender(topic, node.create_publisher(get_message(common.TOPICS[topic].kind), topic, qos)))
        node.create_timer(.1, lambda: cls.motor_subscribers.update(
            i.node_name for i in node.get_subscriptions_info_by_topic("/dynamuhsim/cmd_vel")))
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        import rclpy
        cls.executor.shutdown()
        cls.thread.join(5)
        cls.node.destroy_node()
        rclpy.try_shutdown()

    def start(self, root, *options):
        return subprocess.Popen([sys.executable, str(DATASET / "record.py"), "cat_ngang", "--people", "P01", "--session",
                                 "S01", "--root", str(root), "--auto", *options], stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, env={**os.environ, **self.environment})

    def test_two_runs_end_to_end(self):
        root = folder(self)
        process = self.start(root, "--runs", "2", "--seconds", "4", "--note", "thu nghiem")
        output, _ = process.communicate(timeout=70)
        self.assertEqual(process.returncode, 0, output)
        runs = common.run_folders(root)
        self.assertEqual([r.name for r in runs], ["S01_cat_ngang_P01_01", "S01_cat_ngang_P01_02"])
        meta, report = (json.loads((runs[0] / f).read_text()) for f in ("run.json", "check.json"))
        self.assertTrue(report["ok"], report)
        self.assertEqual((meta["status"], meta["people"], meta["split"], meta["note"], meta["moving"]),
                         ("recorded", ["P01"], "train", "thu nghiem", False))
        self.assertEqual(len(meta["code"]["commit"]), 40)
        self.assertEqual(meta["preflight"]["forecaster"]["social_profile"], "full52")
        self.assertGreater(meta["disk_free_bytes"], 0)
        self.assertGreater(report["topics"]["/tf_static"]["count"], 0)
        self.assertEqual(self.motor_subscribers, set())

    def test_missing_topic_stops_before_recording(self):
        root = folder(self)
        self.muted.add("/perception/fused_objects")
        try:
            output, _ = (process := self.start(root, "--seconds", "3")).communicate(timeout=40)
        finally:
            self.muted.clear()
        self.assertNotEqual(process.returncode, 0)
        self.assertIn("/perception/fused_objects", output)
        self.assertEqual(common.run_folders(root), [])

    def test_ctrl_c_closes_the_bag_and_marks_the_run(self):
        root = folder(self)
        process = self.start(root, "--seconds", "60")
        for line in process.stdout:
            if "ĐANG GHI" in line:
                break
        time.sleep(1)
        process.send_signal(signal.SIGINT)
        process.communicate(timeout=30)
        run, = common.run_folders(root)
        self.assertEqual(json.loads((run / "run.json").read_text())["status"], "aborted")
        self.assertTrue((run / "bag/metadata.yaml").is_file())


if __name__ == "__main__":
    unittest.main()
