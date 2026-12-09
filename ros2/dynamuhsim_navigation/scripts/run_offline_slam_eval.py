#!/usr/bin/env python3
"""Automated E08.6C offline SLAM evaluation runner.

Launches the offline SLAM replay stack (use_sim_time=true, zero real hardware/cmd_vel),
replays a rosbag with --clock and sanitized TF, and exports PGM, YAML, pose graph,
trajectory CSV, runtime statistics, and logs into one run folder.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from typing import List, Optional

from dynamuhsim_control.offline_slam_utils import (
    ADAPTIVE_ODOM_MODES,
    CAMERA_VO_TOPICS,
    ODOM_MODES,
    build_bag_play_cmd,
    get_odom_mode_bag_options,
)


def _wait_for_stack(odom_mode: str, scan_topic: str, timeout_s: float = 40.0) -> bool:
    import rclpy
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState

    required_topics = [scan_topic]
    if odom_mode in ADAPTIVE_ODOM_MODES:
        required_topics.append("/scan_adaptive")
    if odom_mode in ("d2", "wheel_vo_ekf_corrected"):
        required_topics.extend((*CAMERA_VO_TOPICS, "/visual/replay_rgbd", "/visual/odom_validated"))
    rclpy.init()
    node = rclpy.create_node("offline_slam_runner")
    client = node.create_client(GetState, "/slam_toolbox/get_state")
    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline:
            if not client.wait_for_service(timeout_sec=0.5):
                continue
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            response = future.result() if future.done() else None
            if not future.done():
                client.remove_pending_request(future)
            if (response and response.current_state.id == State.PRIMARY_STATE_ACTIVE
                    and all(node.count_subscribers(topic) for topic in required_topics)):
                return True
            rclpy.spin_once(node, timeout_sec=0.15)
        return False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _save_slam_artifacts(run_dir: str) -> None:
    map_prefix = os.path.join(run_dir, "map")
    posegraph_prefix = os.path.join(run_dir, "posegraph")

    save_cmd = [
        "ros2",
        "service",
        "call",
        "/slam_toolbox/save_map",
        "slam_toolbox/srv/SaveMap",
        f"{{name: {{data: '{map_prefix}'}}}}",
    ]
    res = subprocess.run(save_cmd, capture_output=True, text=True, timeout=20.0)
    if res.returncode != 0 or not os.path.exists(map_prefix + ".pgm"):
        fallback = [
            "ros2",
            "run",
            "nav2_map_server",
            "map_saver_cli",
            "-f",
            map_prefix,
            "--ros-args",
            "-p",
            "save_map_timeout:=10000.0",
        ]
        subprocess.run(fallback, check=False, timeout=20.0)

    ser_cmd = [
        "ros2",
        "service",
        "call",
        "/slam_toolbox/serialize_map",
        "slam_toolbox/srv/SerializePoseGraph",
        f"{{filename: '{posegraph_prefix}'}}",
    ]
    subprocess.run(ser_cmd, check=False, timeout=20.0)


def _shutdown_process_group(proc: subprocess.Popen, timeout_s: float = 8.0) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except OSError:
        return
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return
        time.sleep(0.2)
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=3.0)
    except (OSError, subprocess.TimeoutExpired):
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except OSError:
            pass


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run E08.6C offline SLAM evaluation on a recorded rosbag2."
    )
    parser.add_argument("--bag", required=True, help="Path to input rosbag2 directory.")
    parser.add_argument(
        "--run-name",
        default="",
        help="Run subdirectory name (default: baseline_<timestamp>).",
    )
    parser.add_argument(
        "--out-root",
        default="/home/wina_robot/offline_slam_runs",
        help="Root directory for run outputs.",
    )
    parser.add_argument(
        "--slam-mode",
        choices=["sync", "async"],
        default="sync",
        help="slam_toolbox node type ('sync' recommended for offline replay).",
    )
    parser.add_argument(
        "--slam-params",
        default="",
        help="Optional override path to slam_toolbox YAML config.",
    )
    parser.add_argument(
        "--adaptive-params",
        default="",
        help="Optional adaptive odometry YAML override for D0–D2.",
    )
    parser.add_argument(
        "--scan-topic",
        default="/scan",
        help="LaserScan topic for slam_toolbox (auto-set to /scan_slam when --scan-max-range is set).",
    )
    parser.add_argument(
        "--scan-min-range",
        type=float,
        default=0.12,
        help="Minimum range (m) for scan_range_filter_node.",
    )
    parser.add_argument(
        "--scan-max-range",
        type=float,
        default=0.0,
        help="Enable scan_range_filter_node (/scan -> /scan_slam) with this max range in meters (0 = disabled).",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=1.0,
        help="Playback speed multiplier passed to ros2 bag play -r.",
    )
    parser.add_argument(
        "--start-offset",
        type=float,
        default=0.0,
        help="Optional playback start offset in seconds.",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Optional playback duration limit in seconds (0 = full bag).",
    )
    parser.add_argument(
        "--include-camera",
        action="store_true",
        help="Include camera topics during playback (needed only for VO/visual SLAM).",
    )
    parser.add_argument(
        "--strip-odom-base",
        action="store_true",
        help="Strip odom->base_footprint from /bag/tf (auto-enabled when --odom-mode != bag).",
    )
    parser.add_argument(
        "--odom-mode",
        choices=ODOM_MODES,
        default="bag",
        help="Odometry source, including D0–D2 and the corrected VO baseline.",
    )
    parser.add_argument(
        "--rviz",
        action="store_true",
        help="Open RViz2 with use_sim_time=true.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if not os.path.exists(args.bag):
        print(f"ERROR: bag path does not exist: {args.bag}", file=sys.stderr)
        return 2

    adaptive = args.odom_mode in ADAPTIVE_ODOM_MODES
    if adaptive and args.scan_max_range == 0:
        args.scan_max_range = 8.0
    if adaptive and args.scan_topic == "/scan_adaptive":
        print("ERROR: /scan_adaptive is reserved for TF-aligned frontend output.", file=sys.stderr)
        return 2

    run_started = time.time()
    run_name = args.run_name or f"baseline_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    run_dir = os.path.join(args.out_root, run_name)
    os.makedirs(run_dir, exist_ok=True)

    with open(os.path.join(run_dir, "run_config.json"), "w", encoding="utf-8") as fh:
        json.dump(vars(args), fh, indent=2)

    enable_scan_filter = args.scan_max_range > 0.0
    effective_scan_topic = "/scan_slam" if (enable_scan_filter and args.scan_topic == "/scan") else args.scan_topic
    mode_topics, mode_strip_odom, mode_remap_ekf, extra_remaps = get_odom_mode_bag_options(
        args.odom_mode
    )
    strip_odom_base = bool(args.strip_odom_base or mode_strip_odom)
    remap_ekf = bool(args.strip_odom_base or mode_remap_ekf)
    topics = None if args.include_camera else mode_topics

    launch_cmd = [
        "ros2",
        "launch",
        "dynamuhsim_navigation",
        "offline_slam_replay.launch.py",
        f"slam_mode:={args.slam_mode}",
        f"odom_mode:={args.odom_mode}",
        f"scan_topic:={effective_scan_topic}",
        f"enable_scan_filter:={'true' if enable_scan_filter else 'false'}",
        f"scan_min_range_m:={args.scan_min_range:.3f}",
        f"scan_max_range_m:={args.scan_max_range if enable_scan_filter else 8.0:.3f}",
        "strip_map_odom:=true",
        f"strip_odom_base:={'true' if strip_odom_base else 'false'}",
        f"output_dir:={run_dir}",
        f"rviz:={'true' if args.rviz else 'false'}",
    ]
    if args.slam_params:
        launch_cmd.append(f"slam_params_file:={args.slam_params}")
    if adaptive:
        from ament_index_python.packages import get_package_share_directory

        default_params = os.path.join(get_package_share_directory("dynamuhsim_navigation"),
                                      "config", "adaptive_odometry.yaml")
        params_path = os.path.join(os.path.abspath(run_dir), "adaptive_params.yaml")
        params_source = args.adaptive_params or default_params
        if os.path.realpath(params_source) != os.path.realpath(params_path):
            shutil.copyfile(params_source, params_path)
        launch_cmd.append(f"adaptive_params_file:={params_path}")

    bag_cmd = build_bag_play_cmd(
        bag_path=args.bag,
        rate=args.rate,
        topics=topics,
        remap_odom_filtered=remap_ekf,
        start_offset_s=args.start_offset,
        playback_duration_s=args.duration,
        extra_remaps=extra_remaps,
    )

    if args.odom_mode in ("d2", "wheel_vo_ekf_corrected"):
        qos_path = os.path.join(run_dir, "camera_replay_qos.yaml")
        with open(qos_path, "w", encoding="utf-8") as qos_file:
            for topic in CAMERA_VO_TOPICS:
                qos_file.write(f"{topic}:\n  history: keep_last\n  depth: 32\n  reliability: reliable\n  durability: volatile\n")
        bag_cmd[4:4] = ["--qos-profile-overrides-path", qos_path]

    slam_log = open(os.path.join(run_dir, "slam_replay.log"), "w", encoding="utf-8")
    bag_log = open(os.path.join(run_dir, "bag_play.log"), "w", encoding="utf-8")
    launch_proc: Optional[subprocess.Popen] = None
    bag_returncode = 0

    try:
        print(f"[E08.6C] Launching offline SLAM stack -> {run_dir}")
        launch_proc = subprocess.Popen(
            launch_cmd,
            stdout=slam_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        if not _wait_for_stack(args.odom_mode, "/scan" if enable_scan_filter else effective_scan_topic):
            print("ERROR: offline SLAM stack did not become ready.", file=sys.stderr)
            return 1

        print(f"[E08.6C] Replaying bag: {' '.join(bag_cmd)}")
        bag_res = subprocess.run(bag_cmd, stdout=bag_log, stderr=subprocess.STDOUT)
        bag_returncode = bag_res.returncode
        if bag_returncode != 0:
            print(
                f"WARN: ros2 bag play exited with code {bag_res.returncode}",
                file=sys.stderr,
            )

        print("[E08.6C] Bag finished; draining scan queue and saving artifacts...")
        time.sleep(2.5)
        _save_slam_artifacts(run_dir)
    finally:
        if launch_proc is not None:
            _shutdown_process_group(launch_proc)
        slam_log.close()
        bag_log.close()

    expected = [
        "map.pgm",
        "map.yaml",
        "posegraph.posegraph",
        "posegraph.data",
        "trajectory.csv",
        "runtime_stats.json",
        "slam_replay.log",
        "bag_play.log",
    ]
    required = ["map.pgm", "map.yaml", "trajectory.csv"]
    if adaptive:
        required.extend(("adaptive_odometry.csv", "adaptive_stats.json", "posegraph.posegraph", "posegraph.data"))
    if args.odom_mode in ("d2", "wheel_vo_ekf_corrected"):
        required.extend(("rgbd_sync_stats.json", "vo_replay_stats.json"))
    if adaptive:
        expected.append("adaptive_params.yaml")
    expected.extend(f for f in required if f not in expected)
    present = {}
    for filename in expected:
        path = os.path.join(run_dir, filename)
        present[filename] = os.path.isfile(path) and os.stat(path).st_mtime >= run_started
    print(f"[E08.6C] Artifacts in {run_dir}: {json.dumps(present)}")
    return 0 if bag_returncode == 0 and all(present[f] for f in required) else 1


if __name__ == "__main__":
    raise SystemExit(main())
