"""Pure-Python helpers for E08.6C offline SLAM bag replay, TF sanitization, and logging."""
from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple


TRAJECTORY_CSV_HEADER = (
    "sim_time_s,map_x,map_y,map_yaw,odom_x,odom_y,odom_yaw"
)

DEFAULT_NON_CAMERA_TOPICS = (
    "/scan",
    "/tf",
    "/tf_static",
    "/wheel/odom",
    "/dynamuhsim/imu/data_raw",
    "/dynamuhsim/joint_states",
    "/odometry/filtered",
)

CAMERA_VO_TOPICS = (
    "/camera/camera/color/image_raw",
    "/camera/camera/color/camera_info",
    "/camera/camera/aligned_depth_to_color/image_raw",
)

VO_OUTPUT_REMAPS = (
    "/visual/odom:=/bag/visual_odom",
    "/visual/odom_validated:=/bag/visual_odom_validated",
    "/odom_info:=/bag/odom_info",
    "/visual/quality_gate_status:=/bag/visual_quality_gate_status",
)


ADAPTIVE_ODOM_MODES = ("d0", "d1", "d2")
ODOM_MODES = ("bag", "wheel_ekf", "wheel_vo_ekf", "wheel_vo_ekf_corrected", *ADAPTIVE_ODOM_MODES)


def get_odom_mode_bag_options(odom_mode: str) -> Tuple[List[str], bool, bool, List[str]]:
    """Return (topics, strip_odom_base, remap_odom_filtered, extra_remaps) for odom_mode."""
    if odom_mode == "bag":
        return list(DEFAULT_NON_CAMERA_TOPICS), False, False, []
    if odom_mode in ("wheel_ekf", "d0", "d1"):
        return list(DEFAULT_NON_CAMERA_TOPICS), True, True, []
    if odom_mode in ("wheel_vo_ekf", "wheel_vo_ekf_corrected", "d2"):
        return (
            list(DEFAULT_NON_CAMERA_TOPICS) + list(CAMERA_VO_TOPICS),
            True,
            True,
            list(VO_OUTPUT_REMAPS),
        )
    raise ValueError(f"Unsupported odom_mode: {odom_mode!r}")


def normalize_frame_id(frame_id: str) -> str:
    """Normalize a TF frame identifier by trimming whitespace and leading '/'."""
    return frame_id.strip().lstrip("/")


def filter_tf_transforms(
    transforms: Iterable[object],
    strip_pairs: Sequence[Tuple[str, str]],
) -> List[object]:
    """Return transforms whose (parent, child) pair is not in ``strip_pairs``.

    Args:
        transforms: Sequence of ``geometry_msgs.msg.TransformStamped`` (or mock objects
            with ``header.frame_id`` and ``child_frame_id``).
        strip_pairs: Sequence of ``(parent_frame, child_frame)`` pairs to drop.
    """
    normalized_strip = {
        (normalize_frame_id(parent), normalize_frame_id(child))
        for parent, child in strip_pairs
    }
    kept: List[object] = []
    for transform in transforms:
        parent = normalize_frame_id(transform.header.frame_id)
        child = normalize_frame_id(transform.child_frame_id)
        if (parent, child) not in normalized_strip:
            kept.append(transform)
    return kept


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Compute planar yaw (radians) from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def build_bag_play_cmd(
    bag_path: str,
    rate: float = 1.0,
    clock_hz: int = 100,
    topics: Optional[Sequence[str]] = None,
    remap_odom_filtered: bool = False,
    start_offset_s: float = 0.0,
    playback_duration_s: float = 0.0,
    extra_remaps: Optional[Sequence[str]] = None,
) -> List[str]:
    """Build a safe ``ros2 bag play`` command for offline SLAM evaluation.

    Always remaps ``/tf`` -> ``/bag/tf`` so an external TF sanitizer can strip any
    recorded ``map -> odom`` transform, and isolates ``/cmd_vel`` and
    ``/dynamuhsim/cmd_vel`` so recorded velocity commands cannot drive real motors.
    """
    if rate <= 0.0:
        raise ValueError(f"rate must be > 0, got {rate}")
    if clock_hz <= 0:
        raise ValueError(f"clock_hz must be > 0, got {clock_hz}")

    remaps = [
        "/tf:=/bag/tf",
        "/cmd_vel:=/bag/cmd_vel",
        "/dynamuhsim/cmd_vel:=/bag/dynamuhsim_cmd_vel",
    ]
    if remap_odom_filtered:
        remaps.append("/odometry/filtered:=/bag/odometry_filtered")
    if extra_remaps:
        remaps.extend(extra_remaps)

    cmd = [
        "ros2",
        "bag",
        "play",
        bag_path,
        "--clock",
        str(clock_hz),
        "-r",
        f"{rate:.4g}",
        "--disable-keyboard-controls",
        "--remap",
        *remaps,
    ]
    if start_offset_s > 0.0:
        cmd.extend(["--start-offset", f"{start_offset_s:.3f}"])
    if playback_duration_s > 0.0:
        cmd.extend(["--playback-duration", f"{playback_duration_s:.3f}"])
    if topics:
        cmd.extend(["--topics", *topics])
    return cmd


def format_trajectory_row(
    sim_time_s: float,
    map_x: float,
    map_y: float,
    map_yaw: float,
    odom_x: float,
    odom_y: float,
    odom_yaw: float,
) -> str:
    """Format one CSV row for ``trajectory.csv``."""
    return (
        f"{sim_time_s:.6f},{map_x:.5f},{map_y:.5f},{map_yaw:.6f},"
        f"{odom_x:.5f},{odom_y:.5f},{odom_yaw:.6f}"
    )


def filter_laser_scan_ranges(
    ranges: Sequence[float],
    sensor_range_min: float,
    sensor_range_max: float,
    filter_min_m: float,
    filter_max_m: float,
    replace_with: str = "nan",
) -> Tuple[List[float], int, int]:
    """Filter LaserScan ranges to ``[eff_min, eff_max]`` without creating false cutoff obstacles.

    Beams that are non-finite or outside the allowed interval are replaced with
    ``NaN`` (default) or ``+inf``, both of which SLAM Toolbox/Karto ignore rather
    than treating as occupied hits or boundary points.

    Returns:
        (filtered_ranges, kept_finite_count, rejected_finite_count)
    """
    if replace_with not in ("nan", "inf"):
        raise ValueError(f"replace_with must be 'nan' or 'inf', got {replace_with!r}")
    fill = math.nan if replace_with == "nan" else math.inf

    eff_min = max(float(sensor_range_min), float(filter_min_m))
    if filter_max_m > 0.0:
        eff_max = min(float(sensor_range_max), float(filter_max_m))
    else:
        eff_max = float(sensor_range_max)

    out: List[float] = []
    kept = 0
    rejected = 0
    for r in ranges:
        rf = float(r)
        if not math.isfinite(rf) or rf < float(sensor_range_min) or rf > float(sensor_range_max):
            out.append(fill if not math.isnan(rf) and replace_with == "nan" else rf)
            continue
        if rf < eff_min or rf > eff_max:
            out.append(fill)
            rejected += 1
        else:
            out.append(rf)
            kept += 1
    return out, kept, rejected
