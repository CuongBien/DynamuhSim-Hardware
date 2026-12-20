"""Keep Nav2 planning and smoothing consistent with the permitted drive axes."""


def resolve_drive_mode(drive_mode, allow_strafe):
    """Accept the old strafe flag, rejecting contradictory explicit settings."""
    if drive_mode not in ("mecanum", "diff_drive"):
        raise ValueError("drive_mode must be mecanum or diff_drive")
    if allow_strafe != (drive_mode == "mecanum"):
        raise ValueError("drive_mode conflicts with allow_strafe; remove allow_strafe or match the mode")
    return allow_strafe


def apply_strafe_policy(config, allow_strafe):
    """Constrain the controller as well as its output when strafe is disabled."""
    if allow_strafe:
        return
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]
    controller.update(
        motion_model="DiffDrive", vy_max=0.0, vy_std=0.0, ay_max=0.0, ay_min=0.0,
    )
    smoother = config["velocity_smoother"]["ros__parameters"]
    for key in ("max_velocity", "min_velocity", "max_accel", "max_decel"):
        limits = list(smoother[key])
        limits[1] = 0.0
        smoother[key] = limits


def apply_flat_floor_limits(config):
    """Limit the supervised demo before the terrain and collision checks."""
    controller_params = config["controller_server"]["ros__parameters"]
    controller = controller_params["FollowPath"]
    # CAUTION deliberately reduces the speed near the blind area. Count smaller
    # real advances as progress while keeping the deadline for a stopped robot.
    progress = controller_params.get("progress_checker", {})
    if "required_movement_radius" in progress:
        progress["required_movement_radius"] = min(progress["required_movement_radius"], 0.12)
    if controller["motion_model"] == "Omni":
        controller["vx_max"] = min(controller["vx_max"], 0.22)
        controller["vx_min"] = max(controller["vx_min"], -0.12)
        controller["vy_max"] = min(controller["vy_max"], 0.15)
        controller["wz_max"] = min(controller["wz_max"], 0.75)
        # Use one pass with the same batch and horizon. The smaller noise fits
        # these limits and reduces samples that saturate their velocity bounds.
        controller["iteration_count"] = 1
        for name, limit in (("vx_std", 0.14), ("vy_std", 0.09), ("wz_std", 0.32)):
            controller[name] = min(controller[name], limit)
    else:
        controller["vx_max"] = min(controller["vx_max"], 0.16)
        controller["vx_min"] = max(controller["vx_min"], -0.10)
        controller["wz_max"] = min(controller["wz_max"], 0.65)
    if controller["vx_min"] < 0.0:
        controller["PathAngleCritic"]["mode"] = 1  # Score forward and reverse path angles symmetrically.
        forward_cost = controller["PreferForwardCritic"]
        forward_cost["cost_weight"] = min(forward_cost["cost_weight"], 1.0)
    upper = (controller["vx_max"], controller["vy_max"], controller["wz_max"])
    lower = (controller["vx_min"], -controller["vy_max"], -controller["wz_max"])
    smoother = config["velocity_smoother"]["ros__parameters"]
    smoother["max_velocity"] = [min(a, b) for a, b in zip(smoother["max_velocity"], upper)]
    smoother["min_velocity"] = [max(a, b) for a, b in zip(smoother["min_velocity"], lower)]
