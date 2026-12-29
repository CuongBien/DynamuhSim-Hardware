"""Social scoring of AI pedestrian forecasts for the E09 Nav2 runtime configuration."""
from pathlib import Path

import yaml

# Closed-loop MPPI tests: 6 starts yielding to a head-on person about 0.7 s later than 8, 10 gains nothing.
DEFAULT_WEIGHT = 8.0

# social_profile:=near_far, V4 planner. What happens within near_horizon seconds is acted on at once. A later conflict
# only shapes the plan: it must be likelier (far_enter), last (far_confirm, s), and never stops the robot (far_speed,
# part of the cruise speed). Without these every conflict in the next 3.5 s counts the same, as in dual.
NEAR_FAR = {"near_horizon": 1.5, "far_enter": 0.30, "far_confirm": 0.3, "far_speed": 0.5}

# social_profile:=gst. The thresholds of the planner were chosen for dual, whose forecasts are too sure of themselves.
# GST knows how unsure it is, so with the same thresholds the robot reacts late and never gives up the side it took.
# caution multiplies the thresholds of a conflict, side_evidence is the chance needed to change sides (0.85 for dual).
# Chosen on six sessions of the THÖR-MAGNI train days, see docs/SOCIAL_GST.md.
GST = {"caution": 0.5, "side_evidence": 0.58}

# Settings of the V4 planner by profile. The others use the defaults of the critic.
PLANNERS = {"near_far": NEAR_FAR, "gst": GST}


def add_social_critic(params, weight, planning="grid", model_veto=True, horizons=None):
    if planning not in ("grid", "predictive"):
        raise ValueError("Bad social_planning")
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    if (local["global_frame"], local["robot_base_frame"]) != ("odom", "base_footprint"):
        raise ValueError("Social grid requires odom and base_footprint")
    server = params["controller_server"]["ros__parameters"]
    mppi = server["FollowPath"]
    if (
        mppi["plugin"] != "nav2_mppi_controller::MPPIController"
        or mppi.get("motion_model") not in ("Omni", "DiffDrive")
    ):
        raise ValueError("Expected E09 FollowPath with MPPI Omni or DiffDrive")
    critics = mppi["critics"]
    if not isinstance(critics, list) or not {
        "CostCritic",
        "ObstaclesCritic",
    }.intersection(critics):
        raise ValueError("Retain the existing obstacle critic")
    if "SocialGridCritic" in critics or "SocialGridCritic" in mppi:
        raise ValueError("Select a baseline YAML without SocialGridCritic")
    weight = float(weight)
    if not 0 <= weight < float("inf"):
        raise ValueError("social_weight must be finite and non-negative")
    critics.append("SocialGridCritic")
    mppi["SocialGridCritic"] = {
        "enabled": True,
        "topic": "/social/grid",
        "cost_weight": weight,
        "max_age": 0.60,
    }
    if planning == "predictive":
        mppi["SocialGridCritic"].update(
            predictive=True,
            cruise_speed=float(mppi["vx_max"]),
            lateral_speed=float(mppi["vy_max"]) if mppi["motion_model"] == "Omni" else 0.0,
            separation=0.65,
            passing_separation=0.45,  # only for people standing in the way of a narrow route
            deceleration=0.30,
            model_veto=bool(model_veto),  # ablation E3: false restores the plain straight-line hypothesis
            **(horizons or {}),
        )


def social_overrides(profiles, controller_drive, weight, planning, model_veto=True, horizons=None):
    """Controller parameters adding the social critic to launches that pass profile files to Nav2."""
    merged = {}
    for path in profiles:
        _merge(merged, yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {})
    mppi = merged["controller_server"]["ros__parameters"]["FollowPath"]
    for key, value in controller_drive.items():
        mppi[key.removeprefix("FollowPath.")] = value
    add_social_critic(merged, weight, planning, model_veto, horizons)
    return {
        "FollowPath.critics": mppi["critics"],
        **{f"FollowPath.SocialGridCritic.{key}": value for key, value in mppi["SocialGridCritic"].items()},
    }


def _merge(base, extra):
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
