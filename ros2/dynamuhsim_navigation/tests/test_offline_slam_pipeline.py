"""Unit tests for E08.6C.1 offline SLAM replay pipeline helpers and config."""
from __future__ import annotations

import math
import os
import sys
from types import SimpleNamespace

import pytest
import yaml

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from dynamuhsim_control.offline_slam_utils import (  # noqa: E402
    TRAJECTORY_CSV_HEADER,
    build_bag_play_cmd,
    filter_tf_transforms,
    format_trajectory_row,
    get_odom_mode_bag_options,
    normalize_frame_id,
    quaternion_to_yaw,
)


def _tf(parent: str, child: str):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=parent),
        child_frame_id=child,
    )


def test_filter_tf_strips_map_odom_and_preserves_other_edges():
    transforms = [
        _tf("/map", "odom"),
        _tf("odom", "base_footprint"),
        _tf("base_link", "front_left_wheel_link"),
    ]
    kept = filter_tf_transforms(transforms, [("map", "odom")])
    assert [(normalize_frame_id(t.header.frame_id), t.child_frame_id) for t in kept] == [
        ("odom", "base_footprint"),
        ("base_link", "front_left_wheel_link"),
    ]


def test_filter_tf_can_strip_odom_base_for_ekf_recompute():
    transforms = [
        _tf("map", "odom"),
        _tf("odom", "/base_footprint"),
        _tf("base_link", "rear_right_wheel_link"),
    ]
    kept = filter_tf_transforms(
        transforms, [("map", "odom"), ("odom", "base_footprint")]
    )
    assert [(t.header.frame_id, t.child_frame_id) for t in kept] == [
        ("base_link", "rear_right_wheel_link"),
    ]


def test_build_bag_play_cmd_isolates_tf_and_cmd_vel():
    cmd = build_bag_play_cmd(
        "/tmp/test_bag",
        rate=1.5,
        topics=["/scan", "/tf", "/tf_static"],
        remap_odom_filtered=True,
    )
    assert "--clock" in cmd
    assert "--disable-keyboard-controls" in cmd
    assert "/tf:=/bag/tf" in cmd
    assert "/cmd_vel:=/bag/cmd_vel" in cmd
    assert "/dynamuhsim/cmd_vel:=/bag/dynamuhsim_cmd_vel" in cmd
    assert "/odometry/filtered:=/bag/odometry_filtered" in cmd
    assert "--topics" in cmd
    assert "/scan" in cmd


def test_build_bag_play_cmd_rejects_invalid_rate():
    with pytest.raises(ValueError):
        build_bag_play_cmd("/tmp/test_bag", rate=0.0)


def test_quaternion_to_yaw_and_trajectory_row():
    yaw_90 = quaternion_to_yaw(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    assert yaw_90 == pytest.approx(math.pi / 2.0, abs=1e-6)
    assert TRAJECTORY_CSV_HEADER.startswith("sim_time_s,")
    row = format_trajectory_row(12.5, 1.0, 2.0, 0.5, 1.1, 2.1, 0.52)
    assert row == "12.500000,1.00000,2.00000,0.500000,1.10000,2.10000,0.520000"


def test_offline_slam_config_and_launch_safety():
    cfg_path = os.path.join(PKG_ROOT, "config", "slam_toolbox_offline.yaml")
    with open(cfg_path, "r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    params = cfg["slam_toolbox"]["ros__parameters"]
    assert params["use_sim_time"] is True
    assert params["tf_buffer_duration"] >= 3600.0
    assert params["resolution"] == pytest.approx(0.03)

    launch_path = os.path.join(PKG_ROOT, "launch", "offline_slam_replay.launch.py")
    with open(launch_path, "r", encoding="utf-8") as fh:
        launch_src = fh.read()
    for forbidden in ("micro_ros_agent", "sllidar", "realsense2_camera", "cmd_vel_bridge"):
        assert forbidden not in launch_src


def test_get_odom_mode_bag_options_isolates_recomputed_topics():
    t_bag, strip_b, remap_b, extra_b = get_odom_mode_bag_options("bag")
    assert not strip_b and not remap_b and extra_b == []
    assert "/camera/camera/color/image_raw" not in t_bag

    _t_ekf, strip_e, remap_e, extra_e = get_odom_mode_bag_options("wheel_ekf")
    assert strip_e and remap_e and extra_e == []

    t_vo, strip_v, remap_v, extra_v = get_odom_mode_bag_options("wheel_vo_ekf")
    assert strip_v and remap_v
    assert "/camera/camera/color/image_raw" in t_vo
    assert "/camera/camera/aligned_depth_to_color/image_raw" in t_vo
    assert "/visual/odom:=/bag/visual_odom" in extra_v

    with pytest.raises(ValueError):
        get_odom_mode_bag_options("invalid_mode")
