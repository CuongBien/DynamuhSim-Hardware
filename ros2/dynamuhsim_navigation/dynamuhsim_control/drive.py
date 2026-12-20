"""Keep the lateral (vy) limits of MPPI, the velocity smoother and CommandOwner consistent.

The velocity smoother runs after MPPI and clamps each axis, so a zero Y limit there
silently removes every lateral command MPPI planned. FollowPath is the single source
of truth: vy_max, ay_max and ay_min are copied into the smoother's Y axis.

  DiffDrive        MPPI samples no vy. Smoother Y and CommandOwner strafe are locked.
  Omni, strafe     Smoother Y follows FollowPath (mecanum X-pattern, E03.1).
  Omni, no strafe  vy_max forced to 0 and smoother Y locked.
"""

MODELS = ("DiffDrive", "Omni")
KEYS = ("max_velocity", "min_velocity", "max_accel", "max_decel")


def apply_drive_policy(params, allow_strafe):
    """Mutate a Nav2 parameter dict in place. Returns (motion_model, vy, ay), or None
    when FollowPath is not MPPI (other controllers are left untouched)."""
    mppi = params.get("controller_server", {}).get("ros__parameters", {}).get("FollowPath", {})
    if mppi.get("plugin") != "nav2_mppi_controller::MPPIController":
        return None
    # Nav2 MPPI defaults to DiffDrive when motion_model is omitted.
    model = mppi.setdefault("motion_model", "DiffDrive")
    if model not in MODELS:
        raise ValueError(f"FollowPath motion_model must be one of {MODELS}, got {model!r}")
    if model == "Omni" and allow_strafe:
        vy = float(mppi.get("vy_max", 0.0))
        accel = float(mppi.get("ay_max", 0.0))
        decel = float(mppi.get("ay_min", -accel))
        if not (vy > 0.0 and accel > 0.0 and decel < 0.0):
            raise ValueError("Omni strafing needs FollowPath vy_max > 0, ay_max > 0, ay_min < 0")
    else:
        mppi["vy_max"] = 0.0
        vy = accel = decel = 0.0
    smoother = params["velocity_smoother"]["ros__parameters"]
    # 0.0 rather than -0.0 when locked, so the runtime YAML reads unambiguously.
    for key, value in zip(KEYS, (vy, -vy if vy else 0.0, accel, decel)):
        axes = [float(v) for v in smoother[key]]
        if len(axes) != 3:
            raise ValueError(f"velocity_smoother.{key} must have 3 axes [x, y, theta]")
        axes[1] = value
        smoother[key] = axes
    return model, vy, accel

