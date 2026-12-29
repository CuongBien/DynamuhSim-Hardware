"""The launched perception and forecast nodes on fake sensors: LaserScan, person detections and odometry TF.

ROS_DOMAIN_ID=77 python check_ros_graph.py [--seconds 15] [--profiles dual,full52]
ROS_DOMAIN_ID=77 python check_ros_graph.py --seconds 600    also judges memory growth and temperature

Two people walk to and fro in front of a standing robot. near_far runs with social_lidar_movers and a third person, who
walks behind the robot where only the LiDAR sees them. Starts social_depth.launch.py without YOLO, camera, LiDAR driver or
Nav2, and fails if anything in the domain ever offers a velocity topic.
"""

import argparse
import ctypes
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from dynamuhsim_perception_msgs.msg import HumanDetection, HumanDetectionArray
from geometry_msgs.msg import TransformStamped
from mecanum_social_grid.msg import TimedGrid
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG / "scripts"), str(PKG / "test")]
from check_rgbd_ros import stop
from social_check import ARRIVAL_MS, EXPIRY_MS, StatusSummary, expirations, p95, valid_grid
from stgcnn_core import PROFILES

GRID, TRACKS, FUSED = "/social/grid", "/social/tracks", "/perception/fused_objects"
NODES = {"dynamic_perception_node", "sensor_fusion_node", "social_stgcnn"}
CAMERA = "camera_color_optical_frame"
BODY = 0.17  # radius of a fake person, m
WARMUP_S = 5.0
HOTTEST_C = 95.0  # Orin Nano starts to throttle at 99 C
GROWTH_MIB = 10.0  # allowed between the end of the first fifth and the end of a long run
LONG_S = 300
PR_SET_THP_DISABLE = 41


def people(t, behind=False):
    """Positions in odom at t seconds."""
    seen = [[2.0, 1.1 * np.sin(0.7 * t)], [3.0, -1.2 * np.sin(0.5 * t + 1.0)]]
    return np.array(seen + [[-1.9 + 1.2 * np.cos(0.35 * t), 2.4 * np.sin(0.35 * t)]] * behind)


def ranges(angles, t, behind=False):
    """A LiDAR at the origin in a room of 7 x 7 m with these people."""
    direction = np.stack([np.cos(angles), np.sin(angles)], 1)
    out = 3.5 / np.abs(direction).max(1)
    for centre in people(t, behind):
        along = direction @ centre
        inside = BODY**2 - (centre @ centre - along**2)
        hit = (along > 0) & (inside > 0)
        out[hit] = np.minimum(out[hit], along[hit] - np.sqrt(inside[hit]))
    return out


class FakeSensors:
    def __init__(self, node, behind=False):
        self.behind = behind
        self.node, self.rng, self.start = node, np.random.default_rng(1), node.get_clock().now().nanoseconds
        self.scan = node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.humans = node.create_publisher(HumanDetectionArray, "/perception/human_detections", 5)
        self.tf, self.static = TransformBroadcaster(node), StaticTransformBroadcaster(node)
        laser, camera = TransformStamped(), TransformStamped()
        laser.header.frame_id = camera.header.frame_id = "base_footprint"
        laser.child_frame_id, camera.child_frame_id = "laser_frame", CAMERA
        laser.transform.rotation.w, camera.transform.translation.z = 1.0, 0.21
        q = camera.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        self.static.sendTransform([laser, camera])
        self.angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
        self.timers = [node.create_timer(0.02, self.odometry), node.create_timer(0.1, self.lidar), node.create_timer(1 / 15, self.camera)]

    def seconds(self, ns):
        return (ns - self.start) * 1e-9

    def odometry(self):
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = self.node.get_clock().now().to_msg(), "odom", "base_footprint"
        tf.transform.rotation.w = 1.0
        self.tf.sendTransform(tf)

    def lidar(self):
        began = self.node.get_clock().now().nanoseconds - 10**8  # a turn takes 0.1 s, the stamp is its start
        msg = LaserScan(angle_min=-np.pi, angle_max=float(self.angles[-1]), angle_increment=2 * np.pi / 720, scan_time=0.1,
                        time_increment=0.1 / 720, range_min=0.15, range_max=12.0)
        msg.header.stamp, msg.header.frame_id = Time(nanoseconds=began).to_msg(), "laser_frame"
        msg.ranges = (ranges(self.angles, self.seconds(began + 5 * 10**7), self.behind) + self.rng.normal(0, .005, 720)).astype(np.float32).tolist()
        self.scan.publish(msg)

    def camera(self):
        exposed = self.node.get_clock().now().nanoseconds - 5 * 10**7
        msg = HumanDetectionArray(camera_frame_id=CAMERA, inference_time_ms=5.0, processing_time_ms=8.0)
        msg.header.stamp, msg.header.frame_id = Time(nanoseconds=exposed).to_msg(), "odom"
        for x, y in people(self.seconds(exposed)) + self.rng.normal(0, .03, (2, 2)):
            det = HumanDetection(class_name="person", class_id=0, confidence=0.8, has_odom_pose=True, depth_m=float(x), valid_depth_samples=60)
            det.position_odom.x, det.position_odom.y, det.position_odom.z = float(x), float(y), 0.8
            msg.detections.append(det)
        self.humans.publish(msg)


def family(root):
    """PID -> name of a process and everything it started."""
    parents, names = {}, {}
    for stat in Path("/proc").glob("[0-9]*/stat"):
        try:
            head, tail = stat.read_text().rsplit(")", 1)
        except OSError:  # gone meanwhile
            continue
        pid = int(stat.parent.name)
        parents[pid], names[pid] = int(tail.split()[1]), head.split("(", 1)[1]
    found = {root}
    while more := {pid for pid, parent in parents.items() if parent in found} - found:
        found |= more
    return {pid: names[pid] for pid in found if pid in names}


def rss_mib(pid):
    try:
        return int(Path(f"/proc/{pid}/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 2**20
    except (OSError, IndexError):
        return None


def temperatures():
    out = {}
    for zone in Path("/sys/class/thermal").glob("thermal_zone*"):
        try:
            out[(zone / "type").read_text().strip()] = int((zone / "temp").read_text()) / 1000
        except (OSError, ValueError):  # switched off zones cannot be read
            continue
    return out


def available_mib():
    return int(next(line for line in Path("/proc/meminfo").read_text().splitlines() if line.startswith("MemAvailable")).split()[1]) / 1024


def velocity_publishers(node):
    return sorted(f"{topic} [{', '.join(kinds)}]" for topic, kinds in node.get_topic_names_and_types()
                  if ("cmd_vel" in topic or {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"} & set(kinds))
                  and node.count_publishers(topic))


def check(profile, seconds):
    """Returns the report and what is wrong with it."""
    node = rclpy.create_node("fake_sensors")
    wrong, process = [], None
    summary, ages, arrivals, invalid, people_seen, walkers, far = StatusSummary("fused", "mppi"), [], [], 0, [], [], 0.0
    velocity, missing, publishers = set(), {}, {}
    memory, heat, free = {}, {}, []
    sensors = None

    def grid(msg):
        nonlocal invalid, far
        now = node.get_clock().now().nanoseconds
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if not valid_grid(msg, (now - stamp) * 1e-6, "fused") or msg.step_ns != PROFILES[profile].step_ns:
            invalid += 1
            return
        ages.append((now - stamp) * 1e-6)
        arrivals.append(time.monotonic())
        if judged is not None:
            people_seen.append(len(msg.forecasts))
            truth = people(sensors.seconds(stamp), sensors.behind)
            for f in msg.forecasts:
                far = max(far, float(np.linalg.norm(truth - [f.x[0], f.y[0]], axis=1).min()))

    def status(msg):
        if judged is not None:
            summary.add(json.loads(msg.data))
            walkers.append(json.loads(msg.data)["sensors"]["fused"]["lidar_walkers"])
    judged = None
    node.create_subscription(TimedGrid, GRID, grid, qos_profile_sensor_data)
    node.create_subscription(String, TRACKS, status, 5)
    try:
        until = time.monotonic() + 1.5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        used = [t for t in ("/scan", "/tf", FUSED, GRID, "/perception/human_detections") if node.count_publishers(t)]
        if used or velocity_publishers(node):
            raise SystemExit(f"ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']} is in use: {used + velocity_publishers(node)}")
        sensors = FakeSensors(node, profile == "near_far")
        # The kernel merges half-empty 4 KiB pages into 2 MiB ones at a moment of its own choice. That raised the resident
        # size by 24 to 31 MiB with nothing allocated. The nodes inherit this, so growth means memory they asked for.
        if seconds >= LONG_S and ctypes.CDLL(None).prctl(PR_SET_THP_DISABLE, 1, 0, 0, 0):
            raise SystemExit("Huge pages cannot be switched off for this test, memory growth would mean nothing")
        process = subprocess.Popen(["ros2", "launch", "mecanum_social_grid", "social_depth.launch.py", "social_source:=fused",
                                    "social_start_yolo:=false", "social_mode:=mppi", "social_planning:=predictive",
                                    f"social_profile:={profile}", "social_backend:=tensorrt", "rviz:=false",
                                    f"social_lidar_movers:={str(sensors.behind).lower()}",
                                    f"social_memory:={2.5 if profile in ('near_far', 'jmid', 'jmid_risk') else 0.0}"],  # as navigation.launch.py
                                   start_new_session=True, stdout=sys.stderr, stderr=sys.stderr)
        deadline = time.monotonic() + 45
        while not arrivals:
            if time.monotonic() > deadline or process.poll() is not None:
                raise SystemExit(f"{profile}: no grid within 45 s, see the messages above")
            rclpy.spin_once(node, timeout_sec=0.05)
        until = time.monotonic() + WARMUP_S
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        ages.clear()
        arrivals.clear()
        invalid, before = 0, family(process.pid)
        judged = time.monotonic()
        sampled = judged
        while (now := time.monotonic()) < judged + seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
            if now < sampled:
                continue
            sampled += 1.0
            velocity.update(velocity_publishers(node))
            for name in NODES - set(node.get_node_names()):
                missing[name] = missing.get(name, 0) + 1
            for pid, name in before.items():
                memory.setdefault((pid, name), []).append(rss_mib(pid))
            for name, value in temperatures().items():
                heat.setdefault(name, []).append(value)
            free.append(available_mib())
        ended = time.monotonic()
        publishers = {t: node.count_publishers(t) for t in (GRID, TRACKS, FUSED, "/perception/tracked_objects")}
        alive = family(process.pid)
    finally:
        stop(process)
        node.destroy_node()
    gaps = [1000 * (b - a) for a, b in zip(arrivals, arrivals[1:])]
    report = {"profile": profile, "seconds": round(ended - judged, 1), "grids": len(ages), "grid_hz": round(len(ages) / (ended - judged), 2),
              "age_p95_ms": p95(ages), "age_max_ms": round(max(ages, default=-1), 1), "max_between_grids_ms": round(max(gaps, default=-1), 1),
              "invalid_or_late": invalid, "forecasts_mean": round(float(np.mean(people_seen or [0])), 2), "start_error_max_m": round(far, 3),
              **summary.report(), "publishers": publishers, "velocity_publishers": sorted(velocity),
              "available_min_mib": round(min(free)), "temperature_max_c": {k: max(v) for k, v in sorted(heat.items())}}
    if len(ages) < 8 * seconds:
        wrong.append(f"only {len(ages)} grids in {seconds} s, expected 8 Hz or more from 10 Hz LiDAR")
    if invalid:
        wrong.append(f"{invalid} grids malformed or older than {ARRIVAL_MS['fused']:.0f} ms on arrival")
    if ages and (late := expirations(ages, gaps, 1000 * (ended - arrivals[-1]), "fused")):
        wrong.append(f"{late} times the planner was without a grid younger than {EXPIRY_MS['fused']:.0f} ms")
    if report["forecasts_mean"] < 1.8:
        wrong.append(f"{report['forecasts_mean']} forecasts per grid for two people")
    if sensors.behind and np.mean(walkers or [0]) < 0.8:
        wrong.append(f"the person behind the robot was found in {np.mean(walkers or [0]):.0%} of the messages")
    if not sensors.behind and any(walkers):
        wrong.append("LiDAR added people without social_lidar_movers")
    if far > 0.35:
        wrong.append(f"a forecast starts {far:.2f} m from the nearest person")
    expected = {"social_profiles": profile, "fused_configurations": "E2", "inference_backends": "cpu" if not PROFILES[profile].filename and not PROFILES[profile].joint else "tensorrt"}
    for key, value in expected.items():
        if set(report[key]) != {value}:
            wrong.append(f"{key} is {report[key]}, expected {value}")
    if not report["moving_forecasts"]:
        wrong.append("nobody was forecast as moving")
    if any(count != 1 for count in publishers.values()):
        wrong.append(f"publishers {publishers}")
    if velocity:
        wrong.append(f"velocity topics are published: {sorted(velocity)}")
    if missing:
        wrong.append(f"nodes missing from the graph, in samples of 1 s: {missing}")
    if dead := {pid: name for pid, name in before.items() if pid not in alive}:
        wrong.append(f"processes ended during the run: {dead}")
    if (hot := max(max(v) for v in heat.values())) >= HOTTEST_C:
        wrong.append(f"{hot:.1f} C")
    if seconds >= LONG_S:
        report["memory_mib"] = {}
        for (pid, name), values in memory.items():
            values = [v for v in values if v is not None]
            tenth = max(1, len(values) // 10)
            first, last = np.median(values[2 * tenth:3 * tenth]), np.median(values[-tenth:])
            report["memory_mib"][f"{name} {pid}"] = {"after_a_fifth": round(first, 1), "end": round(last, 1), "max": round(max(values), 1)}
            if last - first > GROWTH_MIB:
                wrong.append(f"{name} grew by {last - first:.1f} MiB")
    return report, wrong


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=int, default=15)
    parser.add_argument("--profiles", default="dual")
    args = parser.parse_args()
    if int(os.environ.get("ROS_DOMAIN_ID") or 0) <= 0:
        parser.error("Choose an unused, nonzero ROS_DOMAIN_ID")
    if args.seconds < 5 or (unknown := set(args.profiles.split(",")) - (set(PROFILES) - {"eth"})):
        parser.error(f"at least 5 s, and profiles that the planner accepts, not {unknown}")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    signal.signal(signal.SIGTERM, lambda *_: sys.exit("Stopped"))  # still ends the launched nodes
    rclpy.init(args=[])
    failed = []
    for profile in args.profiles.split(","):
        report, wrong = check(profile, args.seconds)
        print(json.dumps(report, indent=2), flush=True)
        failed += [f"{profile}: {text}" for text in wrong]
    rclpy.try_shutdown()
    if failed:
        raise SystemExit("\n".join(["FAILED", *failed]))
    print("OK")


if __name__ == "__main__":
    main()
