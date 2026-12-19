"""Keep Nav2 planning and smoothing consistent with the permitted drive axes."""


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
