"""Topics, limits and folder layout shared by the dataset tools. Guide: docs/THU_DU_LIEU.md

<root>/chia_tap.yaml                 people of each split, written before the first session
<root>/S01/san.yaml, session.json    floor markers and robot pose of one session
<root>/S01/S01_cat_ngang_P01_01/     bag/, run.json, check.json, reference.csv
<root>/manifests/v1.json             frozen list of runs
"""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import re

import numpy as np
import yaml

ROOT = Path.home() / "dynamuhsim_data"
SPLITS = ("train", "val", "test")
CALIBRATION = "hieu_chuan"
# Folder name: (Vietnamese name, number of people)
SCENARIOS = {
    "doi_dau": ("Đối đầu", 1), "cat_ngang": ("Cắt ngang", 1), "re_vao": ("Rẽ vào tuyến robot", 1),
    "re_ra": ("Rẽ ra xa", 1), "dung_giua_duong": ("Dừng giữa đường", 1), "che_khuat": ("Bị che khuất", 1),
    "hai_nguoi_cat_nhau": ("Hai người cắt nhau", 2), "loi_hep": ("Lối hẹp", 1),
    CALIBRATION: ("Hiệu chuẩn vị trí robot bằng cọc", 0),
}
PERSON, SESSION = re.compile(r"P\d{2}"), re.compile(r"S\d{2}")
DISK_RESERVE = 2 * 10**9
STILL_M, STILL_RAD = .03, np.radians(1.5)
EARLY_S = .05  # a stamp further ahead of the clock than this is a clock problem


@dataclass(frozen=True)
class Limit:
    kind: str
    hz: float = 0  # lowest accepted rate, 0 for topics that are not periodic
    gap: float = 0  # longest accepted silence, s
    age: float = 0  # oldest accepted measurement on arrival (P95), s


# Nominal: LiDAR 10 Hz, camera 15 Hz, EKF 50 Hz. Gaps stay below the 0.5 s at which the tracker drops a history.
# Never add /dynamuhsim/cmd_vel: CommandOwner takes any subscriber of it for the ESP32.
TOPICS = {
    "/tf": Limit("tf2_msgs/msg/TFMessage", 30, .2, .2),
    "/tf_static": Limit("tf2_msgs/msg/TFMessage"),
    "/scan": Limit("sensor_msgs/msg/LaserScan", 7, .4, .3),
    "/odom": Limit("nav_msgs/msg/Odometry", 5, .4, .3),
    "/odometry/filtered": Limit("nav_msgs/msg/Odometry", 30, .2, .2),
    "/perception/human_detections": Limit("dynamuhsim_perception_msgs/msg/HumanDetectionArray", 8, .4, .4),
    "/perception/tracked_objects": Limit("dynamuhsim_perception_msgs/msg/TrackedObjectArray", 7, .4, .4),
    "/perception/fused_objects": Limit("dynamuhsim_perception_msgs/msg/FusedObjectArray", 7, .4, .4),
    "/social/tracks": Limit("std_msgs/msg/String", 5, .4, .4),
    "/social/grid": Limit("mecanum_social_grid/msg/TimedGrid", 5, .4, .4),
    "/social/decision": Limit("mecanum_social_grid/msg/SocialDecision"),
    "/cmd_vel": Limit("geometry_msgs/msg/Twist"),
}
# Silent in the default stack while the robot stands still.
OPTIONAL = {
    "/odom": "chỉ có khi chạy odom_source:=lidar",
    "/social/decision": "chỉ có khi Nav2 đang đi theo goal",
    "/cmd_vel": "chỉ có khi lái tay",
}


def read_json(path):
    return json.loads(Path(path).read_text())


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")


def sha256(*paths):
    digest = hashlib.sha256()
    for path in paths:
        with open(path, "rb") as handle:
            while block := handle.read(1 << 20):
                digest.update(block)
    return digest.hexdigest()


def bag_files(run):
    return sorted((Path(run) / "bag").glob("*.mcap"))


def run_folders(root):
    return sorted(path.parent for path in Path(root).glob("S[0-9][0-9]/*/run.json"))


# Split

def load_split(root):
    """Split of every person."""
    path = Path(root) / "chia_tap.yaml"
    if not path.is_file():
        raise ValueError(f"Thiếu {path}. Chia người vào train, val, test trước buổi thu đầu tiên")
    plan = yaml.safe_load(path.read_text())
    if not isinstance(plan, dict) or set(plan) != set(SPLITS) or not all(isinstance(v, list) and v for v in plan.values()):
        raise ValueError(f"{path} cần đúng ba danh sách không rỗng: train, val, test")
    people = [person for split in SPLITS for person in plan[split]]
    if wrong := [p for p in people if not PERSON.fullmatch(str(p))]:
        raise ValueError(f"Mã người phải có dạng P01, không dùng tên thật: {wrong}")
    if len(set(people)) != len(people):
        raise ValueError(f"{path} có người nằm ở hai tập")
    return {person: split for split in SPLITS for person in plan[split]}


def session_split(root, session, people):
    """The one split of this session, counting the people already recorded in it."""
    split = load_split(root)
    if unknown := [p for p in people if p not in split]:
        raise ValueError(f"{', '.join(unknown)} chưa có trong chia_tap.yaml")
    before = {p for run in run_folders(root) if run.parent.name == session for p in read_json(run / "run.json")["people"]}
    found = {split.get(p, "?") for p in before | set(people)}
    if len(found) > 1:
        raise ValueError(f"Buổi {session} sẽ có người của hai tập ({', '.join(sorted(found))}). Dùng mã buổi khác")
    return found.pop() if found else None


# Measurements of one window, live or from a bag

def yaw_of(q):
    return float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class Watch:
    """Collects messages between start and end (ns, receive time) and judges them."""

    def __init__(self, start, end):
        self.start, self.end = start, end
        self.times = {topic: [] for topic in TOPICS}
        self.ages = {topic: [] for topic in TOPICS}
        self.poses, self.commands = [], 0
        self.seen = {"camera": [], "fused": []}
        self.sensor_ages = {"lidar": [], "camera": []}
        self.forecaster = None

    def add(self, topic, ns, msg):
        if topic != "/tf_static" and not self.start <= ns <= self.end:
            return
        stamp = None
        if topic == "/tf":
            # Other transforms have other clocks: AMCL stamps map -> odom in the future.
            base = [tf for tf in msg.transforms if tf.header.frame_id.strip("/") == "odom"
                    and tf.child_frame_id.strip("/") == "base_footprint"]
            if not base:
                return
            stamp, t = base[-1].header.stamp, base[-1].transform
            self.poses.append((t.translation.x, t.translation.y, yaw_of(t.rotation)))
        elif topic == "/social/tracks":
            state = json.loads(msg.data)
            self.ages[topic].append(ns * 1e-9 - state["stamp"])
            self.forecaster = {k: state.get(k) for k in ("social_profile", "source", "mode", "backend", "fused_ids", "warm_start")}
        elif topic == "/cmd_vel":
            self.commands += any((msg.linear.x, msg.linear.y, msg.angular.z))
        elif topic != "/tf_static":
            stamp = msg.header.stamp
        if stamp is not None:
            self.ages[topic].append((ns - stamp.sec * 10**9 - stamp.nanosec) * 1e-9)
        if topic == "/perception/human_detections":
            self.seen["camera"].append(len(msg.detections) > 0)
        if topic == "/perception/fused_objects":
            people = [o for o in msg.objects if o.class_id == 1]
            self.seen["fused"].append(len(people) > 0)
            for person in people:
                for sensor, age in (("lidar", person.lidar_age_s), ("camera", person.camera_age_s)):
                    if age >= 0:
                        self.sensor_ages[sensor].append(age)
        self.times[topic].append(ns)

    def topic(self, name):
        times, ages = np.sort(self.times[name]), self.ages[name]
        if not len(times):
            return {"count": 0}
        row = {"count": len(times)}
        if TOPICS[name].hz:
            # Silence before the first and after the last message counts too.
            edges = np.concatenate([[self.start], times, [self.end]])
            gaps = np.diff(edges) * 1e-9
            row |= {"hz": round(len(times) / ((self.end - self.start) * 1e-9), 2), "gap_s": round(float(gaps.max()), 3),
                    "gap_at_s": round(float(edges[gaps.argmax()] - self.start) * 1e-9, 2)}
        if ages:
            row |= {"age_p95_s": round(float(np.percentile(ages, 95)), 3), "age_min_s": round(float(min(ages)), 3)}
        return row

    def report(self, moving):
        rows = {name: self.topic(name) for name in TOPICS}
        errors, silent = [], []
        for name, row in rows.items():
            limit = TOPICS[name]
            if not row["count"]:
                replaced = name == "/odometry/filtered" and rows["/odom"]["count"]
                if replaced or name in OPTIONAL and not (moving and name == "/social/decision"):
                    silent.append(name)
                else:
                    errors.append(f"{name}: không có dữ liệu")
                continue
            if limit.hz and row["hz"] < limit.hz:
                errors.append(f"{name}: {row['hz']:.1f} Hz, cần ít nhất {limit.hz:g} Hz")
            if limit.gap and row["gap_s"] > limit.gap:
                errors.append(f"{name}: mất {row['gap_s']:.2f} s từ giây {row['gap_at_s']:.1f}, tối đa {limit.gap:g} s")
            if limit.age and row["age_p95_s"] > limit.age:
                errors.append(f"{name}: phép đo cũ {row['age_p95_s']:.2f} s (P95), tối đa {limit.age:g} s")
            if limit.age and row["age_min_s"] < -EARLY_S:
                errors.append(f"{name}: mốc thời gian đi trước đồng hồ {-row['age_min_s']:.2f} s, kiểm tra đồng hồ")
        pose = None
        if self.poses:
            poses = np.array(self.poses)
            turned = wrap(poses[:, 2] - poses[0, 2])
            pose = [*poses[:, :2].mean(0).tolist(), float(wrap(poses[0, 2] + turned.mean()))]
            shift = float(np.linalg.norm(poses[:, :2] - poses[0, :2], axis=1).max())
            if not moving and (shift > STILL_M or np.abs(turned).max() > STILL_RAD):
                errors.append(f"Robot không đứng yên: dịch {100 * shift:.1f} cm, xoay {np.degrees(np.abs(turned).max()):.1f}°")
        if self.commands and not moving:
            errors.append("/cmd_vel có lệnh khác 0 trong khi robot phải đứng yên")
        return {
            "errors": errors, "silent": silent, "topics": rows, "odom_pose": pose, "forecaster": self.forecaster,
            "people_seen": {k: round(float(np.mean(v)), 3) if v else 0.0 for k, v in self.seen.items()},
            "sensor_age_p95_s": {k: round(float(np.percentile(v, 95)), 3) if v else None for k, v in self.sensor_ages.items()},
        }


def print_report(report):
    print(f"{'topic':32}{'số tin':>8}{'Hz':>8}{'trống (s)':>11}{'tuổi P95 (s)':>14}")
    for name, row in report["topics"].items():
        cells = [row.get(k) for k in ("hz", "gap_s", "age_p95_s")]
        text = "".join(f"{'-' if v is None else format(v, '.2f'):>{w}}" for v, w in zip(cells, (8, 11, 14)))
        print(f"{name:32}{row['count']:8d}{text}")
    for name in report["silent"]:
        print(f"  Không có {name}: {OPTIONAL.get(name, 'đã có /odom thay thế')}")
    for line in report.get("warnings", []):
        print(f"  LƯU Ý: {line}")
    for line in report["errors"]:
        print(f"  LỖI: {line}")
