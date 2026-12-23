"""Keep Nav2 planning and smoothing consistent with the permitted drive axes."""
from pathlib import Path

import yaml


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


def drive_mode_overrides(profiles, drive_mode):
    """Controller, smoother and bridge parameters for launches that pass profile files to Nav2.

    The files describe the default mecanum drive. diff_drive locks the lateral axis on top of
    them, so both modes share one set of tuning files.
    """
    strafe = resolve_drive_mode(drive_mode, drive_mode == "mecanum")
    if strafe:
        return {}, {}, {"allow_strafe": True}
    limits = {}
    for path in profiles:
        params = (yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}).get("velocity_smoother", {})
        for key in ("max_velocity", "min_velocity", "max_accel", "max_decel"):
            if key in params.get("ros__parameters", {}):
                x, _, yaw = params["ros__parameters"][key]
                limits[key] = [float(x), 0.0, float(yaw)]
    controller = {
        "FollowPath.motion_model": "DiffDrive",
        **{f"FollowPath.{key}": 0.0 for key in ("vy_max", "vy_std", "ay_max", "ay_min")},
    }
    return controller, limits, {"allow_strafe": False}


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
    upper = (controller["vx_max"], controller["vy_max"], controller["wz_max"])
    lower = (controller["vx_min"], -controller["vy_max"], -controller["wz_max"])
    smoother = config["velocity_smoother"]["ros__parameters"]
    smoother["max_velocity"] = [min(a, b) for a, b in zip(smoother["max_velocity"], upper)]
    smoother["min_velocity"] = [max(a, b) for a, b in zip(smoother["min_velocity"], lower)]
