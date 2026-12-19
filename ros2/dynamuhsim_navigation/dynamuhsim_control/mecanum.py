"""Keep the lateral (vy) limits of MPPI Omni and the velocity smoother consistent.

The MPPI FollowPath limits (vy_max, ay_max, ay_min) are the single source of truth.
The smoother runs after MPPI and clamps each axis, so a zero Y limit there silently
removes every lateral command that MPPI planned.
"""


def apply_strafe_policy(params, allow_strafe):
    """Mutate a Nav2 parameter dict in place. Returns the (vy_max, ay_max) in use."""
    mppi = params["controller_server"]["ros__parameters"]["FollowPath"]
    if mppi.get("motion_model") != "Omni":
        raise ValueError("Strafing requires FollowPath motion_model: Omni")
    smoother = params["velocity_smoother"]["ros__parameters"]
    if not allow_strafe:
        # Locked: MPPI samples no lateral motion and the smoother clamps Y to zero.
        mppi["vy_max"] = 0.0
        vy, accel, decel = 0.0, 0.0, 0.0
    else:
        vy = float(mppi.get("vy_max", 0.0))
        accel = float(mppi.get("ay_max", 0.0))
        decel = float(mppi.get("ay_min", -accel))
        if not (vy > 0.0 and accel > 0.0 and decel < 0.0):
            raise ValueError("allow_strafe needs FollowPath vy_max > 0 and ay_max > 0")
    for key, value in [
        ("max_velocity", vy),
        ("min_velocity", -vy),
        ("max_accel", accel),
        ("max_decel", decel),
    ]:
        axes = [float(v) for v in smoother[key]]
        if len(axes) != 3:
            raise ValueError(f"velocity_smoother.{key} must have 3 axes [x, y, theta]")
        axes[1] = value
        smoother[key] = axes
    return vy, accel
