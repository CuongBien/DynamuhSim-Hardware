"""Opt-in social scoring for the E09 Nav2 runtime configuration."""


def add_social_critic(params, weight):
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
        "max_age": 0.25,
    }
