"""drive_model / social_mode: dựng params Nav2 lúc chạy (dynamuhsim_control.nav2_profile)."""
from pathlib import Path

import pytest
import yaml

from dynamuhsim_control.nav2_profile import build_nav2_config

CONFIG = Path(__file__).resolve().parents[1] / "config"
BASE = yaml.safe_load((CONFIG / "nav2_mecanum.yaml").read_text())
BASE_CRITICS = BASE["controller_server"]["ros__parameters"]["FollowPath"]["critics"]


def build(**kw):
    args = dict(use_depth=True, use_traversability=True, wheel_ekf=True, supervisor=False)
    args.update(kw)
    return build_nav2_config(BASE, str(CONFIG), **args)


def follow(cfg):
    return cfg["controller_server"]["ros__parameters"]["FollowPath"]


def local(cfg):
    return cfg["local_costmap"]["local_costmap"]["ros__parameters"]


def test_base_is_diffdrive_with_locked_lateral_axis():
    fp = follow(BASE)
    sm = BASE["velocity_smoother"]["ros__parameters"]
    assert fp["motion_model"] == "DiffDrive" and fp["vy_max"] == 0.0
    assert sm["max_velocity"][1] == 0.0 and sm["min_velocity"][1] == 0.0


def test_default_modes_match_previous_launch_behaviour():
    cfg = build()
    assert follow(cfg)["motion_model"] == "DiffDrive"
    assert follow(cfg)["critics"] == BASE_CRITICS
    assert "WindingCritic" not in follow(cfg) and "SocialPredictionCritic" not in follow(cfg)
    assert local(cfg)["obstacle_layer"]["scan"]["topic"] == "/scan"
    assert local(cfg)["voxel_layer"]["depth_mark"]["topic"] == "/camera/obstacles_cloud"
    assert cfg["controller_server"]["ros__parameters"]["odom_topic"] == "/odometry/filtered"
    assert cfg["collision_monitor"]["ros__parameters"]["cmd_vel_out_topic"] == "/cmd_vel_nav_checked"


def test_omni_overlay_opens_mppi_and_smoother_together():
    cfg = build(drive_model="omni")
    fp, sm = follow(cfg), cfg["velocity_smoother"]["ros__parameters"]
    assert fp["motion_model"] == "Omni" and fp["vy_max"] > 0.0
    assert sm["max_velocity"][1] == fp["vy_max"] and sm["min_velocity"][1] == -fp["vy_max"]
    assert sm["max_velocity"][0] == fp["vx_max"]


@pytest.mark.parametrize("mode,winding", [("social", False), ("winding_paper", True), ("winding", True)])
def test_social_modes_add_critics_and_keep_robot_limits(mode, winding):
    cfg = build(social_mode=mode)
    fp = follow(cfg)
    expected = BASE_CRITICS + ["SocialPredictionCritic"] + (["WindingCritic"] if winding else [])
    assert fp["critics"] == expected
    for key in ("motion_model", "vx_max", "vy_max", "wz_max", "time_steps", "batch_size"):
        assert fp[key] == follow(BASE)[key]
    if winding:
        assert fp["WindingCritic"]["side_weight"] == (0.0 if mode == "winding_paper" else 4.0)
    else:
        assert "WindingCritic" not in fp


def test_social_mode_filters_people_only_in_local_costmap():
    cfg = build(social_mode="winding")
    assert local(cfg)["obstacle_layer"]["scan"]["topic"] == "/scan_static"
    assert local(cfg)["voxel_layer"]["depth_mark"]["topic"] == "/camera/obstacles_cloud_static"
    glob = cfg["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]
    assert glob["scan"]["topic"] == "/scan"
    assert glob["depth_mark"]["topic"] == "/camera/obstacles_cloud"
    cm = cfg["collision_monitor"]["ros__parameters"]
    assert cm["depth_points"]["topic"] == "/camera/obstacles_cloud"


def test_social_without_depth_only_swaps_scan():
    cfg = build(social_mode="winding", use_depth=False, use_traversability=False)
    assert local(cfg)["obstacle_layer"]["scan"]["topic"] == "/scan_static"
    assert "voxel_layer" not in local(cfg).get("plugins", [])


def test_invalid_modes_rejected():
    with pytest.raises(ValueError):
        build(drive_model="mecanum")
    with pytest.raises(ValueError):
        build(social_mode="on")
