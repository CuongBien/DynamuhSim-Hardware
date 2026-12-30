"""Social scoring of AI pedestrian forecasts for the E09 Nav2 runtime configuration."""
from pathlib import Path

import yaml

# Closed-loop MPPI tests: 6 starts yielding to a head-on person about 0.7 s later than 8, 10 gains nothing.
DEFAULT_WEIGHT = 8.0

# social_profile:=near_far, V4 planner. What happens within near_horizon seconds is acted on at once. A later conflict
# only shapes the plan: it must be likelier (far_enter), last (far_confirm, s), and never stops the robot (far_speed,
# part of the cruise speed). Without these every conflict in the next 3.5 s counts the same, as in dual.
# enter_probability starts a reaction (0.20 in dual), below accept_probability a manoeuvre is good enough (0.15), and
# proximity_weight is the cost of being close to people (2). Chosen on the train days, see docs/GAN_XA.md.
NEAR_FAR = {"near_horizon": 1.5, "enter_probability": 0.4, "far_enter": 0.4, "far_confirm": 0.3, "far_speed": 0.5,
            "accept_probability": 0.25, "proximity_weight": 12.0}

# jmid and jmid_risk, face to face with one to three people in a corridor: choose the side with more room when they are this
# far away, m, and be there before they come. 0 switches it off, see mecanum_social_grid/src/lane.hpp.
CORRIDOR = {"corridor_ahead": 6.0}

# social_profile:=jmid. Its chance of a conflict counts whole futures of everybody at once, so it is higher than the
# one of a single moment and person and needs a higher threshold. A manoeuvre is good enough below accept_probability.
# proximity_weight: cost of being close to people, 2 in the other profiles. Chosen on the train days, see docs/JMID.md.
JMID = {**NEAR_FAR, "enter_probability": 0.5, "far_enter": 0.5, "accept_probability": 0.3, "proximity_weight": 12.0, **CORRIDOR}

# social_profile:=jmid_risk, same network. risk_aware judges how bad each of the 20 scenarios is, not only how many meet
# the robot, and whether waiting for a better look still leaves a way out. scenario_error is the measured error of the
# forecasts in m, and its growth in m/s: tools/calibrate_jmid.py. A robot that made no progress for stuck_after seconds
# looks for a free way out, before Nav2's own recovery at 8 s. crowd: from so many people met on average on, the robot
# stands out of their way until they are through. Chosen on the train days, see docs/JMID_RISK.md.
JMID_RISK = {"risk_aware": True, "near_horizon": 1.5, "far_confirm": 0.6, "far_speed": 0.5, "proximity_weight": 12.0,
             "comfort_harm": 0.1, "slow_cost": 1.0, "scenario_error": 0.066, "scenario_error_growth": 0.143, "stuck_after": 6.0, "crowd": 2.0,
             **CORRIDOR}
HORIZONS = {"near_far": NEAR_FAR, "jmid": JMID, "jmid_risk": JMID_RISK}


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
