"""Dựng file params Nav2 lúc chạy từ nav2_mecanum.yaml + các overlay, thuần Python để unit test được.

Thứ tự gộp (overlay sau ghi đè overlay trước; list bị THAY THẾ, dict gộp đệ quy):
  1. depth_voxel_costmap.yaml      khi use_depth (use_depth_costmap / traversability / safety)
  2. traversability_costmap.yaml   khi use_traversability
  3. nav2_omni.yaml                khi drive_model == "omni"  (mặc định "diff": giữ nguyên nav2_mecanum.yaml)
  4. nav2_social.yaml              khi social_mode != "off", rồi chỉnh critics và topic local costmap theo mode
Sau đó: odom_topic cho wheel_ekf và topic collision_monitor (như navigation.launch.py trước đây).

social_mode:
  off            stack gốc, không critic xã hội (R0)
  social         + SocialPredictionCritic, local costmap đọc dữ liệu đã xóa người (R2)
  winding_paper  + WindingCritic chỉ J_prog (side_weight = 0, đúng bài báo) (R3)
  winding        + WindingCritic đầy đủ: ý định + yaw thân + cam kết (R4)
"""

from __future__ import annotations

import copy
import os

import yaml

DRIVE_MODELS = ("diff", "omni")
SOCIAL_MODES = ("off", "social", "winding_paper", "winding")

SCAN_STATIC_TOPIC = "/scan_static"
CLOUD_STATIC_TOPIC = "/camera/obstacles_cloud_static"


def deep_merge(base: dict, overlay: dict) -> dict:
    merged = dict(base)
    for key, val in overlay.items():
        if isinstance(val, dict) and isinstance(merged.get(key), dict):
            merged[key] = deep_merge(merged[key], val)
        else:
            merged[key] = val
    return merged


def _load(config_dir: str, filename: str) -> dict:
    with open(os.path.join(config_dir, filename), "r", encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def _params(cfg: dict, *path: str) -> dict:
    node = cfg
    for key in path:
        node = node.setdefault(key, {})
    return node


def apply_social_mode(cfg: dict, social_mode: str) -> dict:
    """Chỉnh critics + topic local costmap sau khi đã gộp nav2_social.yaml. Trả cfg (sửa tại chỗ)."""
    follow = _params(cfg, "controller_server", "ros__parameters", "FollowPath")
    critics = [c for c in follow.get("critics", []) if c not in ("SocialPredictionCritic", "WindingCritic")]
    critics.append("SocialPredictionCritic")
    if social_mode in ("winding_paper", "winding"):
        critics.append("WindingCritic")
        if social_mode == "winding_paper":
            _params(follow, "WindingCritic")["side_weight"] = 0.0
    else:
        follow.pop("WindingCritic", None)
    follow["critics"] = critics

    # Chỉ LOCAL costmap đọc dữ liệu đã xóa người; global costmap và collision_monitor giữ dữ liệu thô.
    local = _params(cfg, "local_costmap", "local_costmap", "ros__parameters")
    obstacle = local.get("obstacle_layer", {})
    if "scan" in str(obstacle.get("observation_sources", "")).split() and isinstance(obstacle.get("scan"), dict):
        obstacle["scan"]["topic"] = SCAN_STATIC_TOPIC
    for layer in ("obstacle_layer", "voxel_layer"):
        src = local.get(layer, {})
        if layer in local.get("plugins", []) and isinstance(src.get("depth_mark"), dict):
            src["depth_mark"]["topic"] = CLOUD_STATIC_TOPIC
    return cfg


def build_nav2_config(base_cfg: dict, config_dir: str, *, use_depth: bool, use_traversability: bool,
                      wheel_ekf: bool, supervisor: bool, drive_model: str = "diff",
                      social_mode: str = "off") -> dict:
    if drive_model not in DRIVE_MODELS:
        raise ValueError(f"drive_model phải là một trong {DRIVE_MODELS}, nhận {drive_model!r}")
    if social_mode not in SOCIAL_MODES:
        raise ValueError(f"social_mode phải là một trong {SOCIAL_MODES}, nhận {social_mode!r}")
    cfg = copy.deepcopy(base_cfg)
    overlays = []
    if use_depth:
        overlays.append("depth_voxel_costmap.yaml")
    if use_traversability:
        overlays.append("traversability_costmap.yaml")
    if drive_model == "omni":
        overlays.append("nav2_omni.yaml")
    if social_mode != "off":
        overlays.append("nav2_social.yaml")
    for filename in overlays:
        cfg = deep_merge(cfg, _load(config_dir, filename))
    if social_mode != "off":
        apply_social_mode(cfg, social_mode)

    if wheel_ekf:
        for node_name in ("controller_server", "bt_navigator", "velocity_smoother"):
            _params(cfg, node_name, "ros__parameters")["odom_topic"] = "/odometry/filtered"
    monitor = _params(cfg, "collision_monitor", "ros__parameters")
    if supervisor:
        monitor.update(
            enable_stamped_cmd_vel=True,
            cmd_vel_in_topic="/traversability/velocity_limit",
            cmd_vel_out_topic="/traversability/collision_checked",
        )
    else:
        monitor.update(
            enable_stamped_cmd_vel=False,
            cmd_vel_in_topic="/cmd_vel_smoothed",
            cmd_vel_out_topic="/cmd_vel_nav_checked",
        )
    return cfg
