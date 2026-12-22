"""Opt-in social scoring for the E09 Nav2 runtime configuration."""


def add_social_critic(params, weight, planning="grid"):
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
            deceleration=0.30,
        )
