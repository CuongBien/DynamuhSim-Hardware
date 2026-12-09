"""Relative geometric, trajectory, and scan-to-map evaluation metrics for E08.6C."""
from __future__ import annotations

import csv
import math
import os
from typing import Dict, List, Optional, Tuple

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

from dynamuhsim_control.offline_slam_utils import quaternion_to_yaw


def _wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def load_occupancy_map(
    map_yaml_path: str,
) -> Tuple[np.ndarray, np.ndarray, float, float, float, np.ndarray]:
    """Load ROS PGM + YAML occupancy map and extract occupied pixel world (x, y).

    Returns:
        (occ_mask_bool, free_mask_bool, resolution, origin_x, origin_y, occ_xy)
    """
    with open(map_yaml_path, "r", encoding="utf-8") as fh:
        meta = yaml.safe_load(fh)
    img_ref = meta["image"]
    img_path = (
        img_ref
        if os.path.isabs(img_ref)
        else os.path.join(os.path.dirname(os.path.abspath(map_yaml_path)), img_ref)
    )
    arr = np.array(Image.open(img_path).convert("L"), dtype=np.uint8)
    res = float(meta["resolution"])
    origin_x, origin_y = float(meta["origin"][0]), float(meta["origin"][1])

    # In trinary mode (negate=0): dark pixels (<100) are occupied, bright (>230) are free
    occ_mask = arr < 100
    free_mask = arr > 230

    rows, cols = np.nonzero(occ_mask)
    h = arr.shape[0]
    xs = origin_x + (cols.astype(np.float64) + 0.5) * res
    ys = origin_y + (h - 1 - rows.astype(np.float64) + 0.5) * res
    occ_xy = np.column_stack([xs, ys]) if xs.size else np.zeros((0, 2), dtype=np.float64)
    return occ_mask, free_mask, res, origin_x, origin_y, occ_xy


def fit_corridor_frame(occ_xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project 2D occupied coordinates into dominant corridor PCA frame (u, v)."""
    if occ_xy.shape[0] < 3:
        return occ_xy.copy(), np.zeros(2), np.eye(2)
    center = np.mean(occ_xy, axis=0)
    centered = occ_xy - center
    cov = np.cov(centered, rowvar=False)
    eigvals, eigvecs = np.linalg.eigh(cov)
    order = np.argsort(eigvals)[::-1]
    basis = eigvecs[:, order]  # columns: u-axis, v-axis
    if basis[0, 0] < 0.0:
        basis[:, 0] = -basis[:, 0]
    # Keep right-handed frame (det = +1) so v>0 consistently points to corridor upper/left side
    if np.linalg.det(basis) < 0.0:
        basis[:, 1] = -basis[:, 1]
    uv = centered @ basis
    return uv, center, basis


def _robust_line_rms(u: np.ndarray, v: np.ndarray, inlier_thresh_m: float = 0.25) -> Tuple[float, float]:
    """Fit v = a*u + b with 2-pass MAD/threshold rejection; return (rms_m, slope_deg)."""
    if u.size < 5 or np.ptp(u) < 1e-3:
        return math.nan, math.nan
    slope, intercept = np.polyfit(u, v, 1)
    resid = np.abs(v - (slope * u + intercept))
    inliers = resid <= inlier_thresh_m
    if np.count_nonzero(inliers) >= max(5, int(0.4 * u.size)):
        slope, intercept = np.polyfit(u[inliers], v[inliers], 1)
        resid_in = v[inliers] - (slope * u[inliers] + intercept)
    else:
        resid_in = v - (slope * u + intercept)
    rms = float(np.sqrt(np.mean(resid_in ** 2)))
    angle_deg = float(math.degrees(math.atan(slope)))
    return rms, angle_deg


def _slice_wall_clusters(vals: np.ndarray, gap_thresh_m: float) -> Tuple[int, float]:
    """Split sorted 1D coordinate samples on gaps >= gap_thresh_m.

    Returns:
        (num_clusters, separation_between_outer_and_inner_cluster_means)
    """
    if vals.size < 2:
        return 1 if vals.size == 1 else 0, 0.0
    s = np.sort(vals)
    diffs = np.diff(s)
    split_idxs = np.where(diffs >= gap_thresh_m)[0]
    if split_idxs.size == 0:
        return 1, 0.0
    clusters = np.split(s, split_idxs + 1)
    # Ignore tiny 1-pixel speckles if main wall has >= 2 pixels; keep clusters >= 1 px when multi-point
    valid_clusters = [c for c in clusters if c.size >= 2]
    if len(valid_clusters) < 2:
        valid_clusters = clusters
    if len(valid_clusters) < 2:
        return 1, 0.0
    means = [float(np.mean(c)) for c in valid_clusters]
    return len(valid_clusters), abs(means[-1] - means[0])


def compute_corridor_map_metrics(
    occ_mask: np.ndarray,
    free_mask: np.ndarray,
    resolution: float,
    occ_xy: np.ndarray,
) -> Dict[str, Optional[float]]:
    """Compute relative geometric quality metrics for a corridor occupancy map."""
    metrics: Dict[str, Optional[float]] = {
        "occupied_cells": int(np.count_nonzero(occ_mask)),
        "free_cells": int(np.count_nonzero(free_mask)),
        "wall_straightness_rms_m": None,
        "upper_wall_rms_m": None,
        "lower_wall_rms_m": None,
        "upper_wall_bend_deg": None,
        "duplicate_wall_slice_frac": None,
        "duplicate_wall_sep_mean_m": None,
        "duplicate_wall_sep_p95_m": None,
        "wall_thickness_p90_m": None,
        "corridor_width_median_m": None,
        "corridor_width_std_m": None,
        "corridor_width_iqr_m": None,
    }
    if occ_xy.shape[0] < 20:
        return metrics

    uv, _, _ = fit_corridor_frame(occ_xy)
    u_all, v_all = uv[:, 0], uv[:, 1]
    u_lo, u_hi = np.percentile(u_all, [10.0, 90.0])
    core = (u_all >= u_lo) & (u_all <= u_hi)
    u_core, v_core = u_all[core], v_all[core]

    # Isolate main corridor wall bands around walkway midpoint (avoid bias if one wall is duplicated)
    v_corridor_seed = v_core[np.abs(v_core) <= 2.5]
    if v_corridor_seed.size >= 10:
        v_lo_p, v_hi_p = np.percentile(v_corridor_seed, [15.0, 85.0])
        v_mid = 0.5 * float(v_lo_p + v_hi_p)
    else:
        v_mid = 0.0
    upper_band = (v_core > v_mid + 0.35) & (v_core < v_mid + 2.5)
    lower_band = (v_core < v_mid - 0.35) & (v_core > v_mid - 2.5)

    upper_rms, upper_ang = _robust_line_rms(u_core[upper_band], v_core[upper_band])
    lower_rms, _ = _robust_line_rms(u_core[lower_band], v_core[lower_band])
    valid_rms = [r for r in (upper_rms, lower_rms) if not math.isnan(r)]
    if not math.isnan(upper_rms):
        metrics["upper_wall_rms_m"] = round(upper_rms, 4)
    if not math.isnan(lower_rms):
        metrics["lower_wall_rms_m"] = round(lower_rms, 4)
    if valid_rms:
        metrics["wall_straightness_rms_m"] = round(sum(valid_rms) / len(valid_rms), 4)

    # Check half-corridor angular bend on solid upper wall
    if np.count_nonzero(upper_band) >= 20:
        uu, vu = u_core[upper_band], v_core[upper_band]
        u_mid = float(np.median(uu))
        _, ang1 = _robust_line_rms(uu[uu < u_mid], vu[uu < u_mid])
        _, ang2 = _robust_line_rms(uu[uu >= u_mid], vu[uu >= u_mid])
        if not math.isnan(ang1) and not math.isnan(ang2):
            metrics["upper_wall_bend_deg"] = round(abs(ang2 - ang1), 3)
        elif not math.isnan(upper_ang):
            metrics["upper_wall_bend_deg"] = 0.0

    # Slide 0.25m bins along corridor length for duplicate wall + width consistency
    bin_w = 0.25
    gap_thresh = max(2.0 * resolution, 0.06)
    edges = np.arange(u_lo, u_hi + bin_w, bin_w)

    dup_seps: List[float] = []
    thicknesses: List[float] = []
    widths: List[float] = []
    upper_slices_tested = 0

    for idx in range(len(edges) - 1):
        in_bin = (u_core >= edges[idx]) & (u_core < edges[idx + 1])
        up_vals = v_core[in_bin & upper_band]
        lo_vals = v_core[in_bin & lower_band]

        if up_vals.size >= 3:
            upper_slices_tested += 1
            thicknesses.append(float(np.ptp(up_vals)))
            n_clusters, sep = _slice_wall_clusters(up_vals, gap_thresh)
            if n_clusters >= 2 and sep >= gap_thresh:
                dup_seps.append(sep)

        if up_vals.size >= 2 and lo_vals.size >= 2:
            # Inner edges of the corridor facing the walkway
            up_inner = float(np.percentile(up_vals, 15.0))
            lo_inner = float(np.percentile(lo_vals, 85.0))
            w = up_inner - lo_inner
            if 0.6 <= w <= 5.0:
                widths.append(w)

    if upper_slices_tested > 0:
        metrics["duplicate_wall_slice_frac"] = round(
            len(dup_seps) / float(upper_slices_tested), 4
        )
        metrics["duplicate_wall_sep_mean_m"] = (
            round(float(np.mean(dup_seps)), 4) if dup_seps else 0.0
        )
        metrics["duplicate_wall_sep_p95_m"] = (
            round(float(np.percentile(dup_seps, 95.0)), 4) if dup_seps else 0.0
        )
        metrics["wall_thickness_p90_m"] = round(
            float(np.percentile(thicknesses, 90.0)), 4
        )

    if len(widths) >= 3:
        w_arr = np.array(widths, dtype=np.float64)
        q25, q75 = np.percentile(w_arr, [25.0, 75.0])
        metrics["corridor_width_median_m"] = round(float(np.median(w_arr)), 4)
        metrics["corridor_width_std_m"] = round(float(np.std(w_arr)), 4)
        metrics["corridor_width_iqr_m"] = round(float(q75 - q25), 4)

    return metrics


def compute_trajectory_metrics(traj_csv_path: str) -> Dict[str, Optional[float]]:
    """Compute path length, end-to-start loop residual, and heading consistency."""
    rows: List[Tuple[float, float, float, float, float, float, float]] = []
    with open(traj_csv_path, "r", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            rows.append((
                float(row["sim_time_s"]),
                float(row["map_x"]),
                float(row["map_y"]),
                float(row["map_yaw"]),
                float(row["odom_x"]),
                float(row["odom_y"]),
                float(row["odom_yaw"]),
            ))
    if len(rows) < 2:
        return {
            "traj_samples": len(rows),
            "path_length_m": None,
            "loop_closure_residual_m": None,
            "raw_odom_loop_residual_m": None,
            "heading_end_vs_start_mod180_deg": None,
            "raw_odom_heading_mod180_deg": None,
        }

    arr = np.array(rows, dtype=np.float64)
    dx = np.diff(arr[:, 1])
    dy = np.diff(arr[:, 2])
    path_len = float(np.sum(np.hypot(dx, dy)))
    loop_res = float(math.hypot(arr[-1, 1] - arr[0, 1], arr[-1, 2] - arr[0, 2]))

    valid_odom = np.isfinite(arr[0, 4]) and np.isfinite(arr[-1, 4])
    odom_loop_res = (
        float(math.hypot(arr[-1, 4] - arr[0, 4], arr[-1, 5] - arr[0, 5]))
        if valid_odom
        else math.nan
    )

    dyaw_deg = abs(math.degrees(_wrap_pi(arr[-1, 3] - arr[0, 3])))
    mod180_deg = min(dyaw_deg, abs(180.0 - dyaw_deg))

    odom_mod180 = math.nan
    if np.isfinite(arr[0, 6]) and np.isfinite(arr[-1, 6]):
        odyaw = abs(math.degrees(_wrap_pi(arr[-1, 6] - arr[0, 6])))
        odom_mod180 = min(odyaw, abs(180.0 - odyaw))

    return {
        "traj_samples": len(rows),
        "sim_duration_s": round(float(arr[-1, 0] - arr[0, 0]), 2),
        "path_length_m": round(path_len, 3),
        "loop_closure_residual_m": round(loop_res, 4),
        "raw_odom_loop_residual_m": round(odom_loop_res, 4) if not math.isnan(odom_loop_res) else None,
        "heading_end_vs_start_mod180_deg": round(mod180_deg, 3),
        "raw_odom_heading_mod180_deg": round(odom_mod180, 3) if not math.isnan(odom_mod180) else None,
    }


def _extract_laser_extrinsic_from_bag(
    bag_path: str, base_frame: str = "base_footprint", laser_frame: str = "laser_frame"
) -> Tuple[float, float, float]:
    """Read planar (x, y, yaw) transform from base_frame to laser_frame via /tf_static."""
    try:
        from rclpy.serialization import deserialize_message
        import rosbag2_py
        from tf2_msgs.msg import TFMessage
    except ImportError:
        return 0.0, 0.0, 0.0

    reader = rosbag2_py.SequentialReader()
    storage_opts = rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap")
    conv_opts = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader.open(storage_opts, conv_opts)
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf_static"]))

    edges: Dict[Tuple[str, str], Tuple[float, float, float]] = {}
    while reader.has_next():
        _topic, data, _t = reader.read_next()
        msg = deserialize_message(data, TFMessage)
        for tr in msg.transforms:
            p = tr.header.frame_id.strip().lstrip("/")
            c = tr.child_frame_id.strip().lstrip("/")
            tx = float(tr.transform.translation.x)
            ty = float(tr.transform.translation.y)
            q = tr.transform.rotation
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            edges[(p, c)] = (tx, ty, yaw)

    if (base_frame, laser_frame) in edges:
        return edges[(base_frame, laser_frame)]
    # Chain base_footprint -> base_link -> laser_frame
    if (base_frame, "base_link") in edges and ("base_link", laser_frame) in edges:
        x1, y1, yaw1 = edges[(base_frame, "base_link")]
        x2, y2, yaw2 = edges[("base_link", laser_frame)]
        c1, s1 = math.cos(yaw1), math.sin(yaw1)
        return x1 + c1 * x2 - s1 * y2, y1 + s1 * x2 + c1 * y2, _wrap_pi(yaw1 + yaw2)
    return 0.0, 0.0, 0.0


def compute_scan_to_map_metrics(
    bag_path: str,
    traj_csv_path: str,
    map_yaml_path: str,
    max_range_m: float = 0.0,
    stride: int = 10,
) -> Dict[str, Optional[float]]:
    """Measure scan-to-map alignment by projecting sampled bag scans via trajectory onto map."""
    try:
        from rclpy.serialization import deserialize_message
        import rosbag2_py
        from sensor_msgs.msg import LaserScan
    except ImportError:
        return {
            "scan_to_map_median_err_mm": None,
            "scan_to_map_p90_err_mm": None,
            "scan_hit_within_6cm_pct": None,
        }

    occ_mask, _free_mask, res, origin_x, origin_y, _ = load_occupancy_map(map_yaml_path)
    if not occ_mask.any():
        return {
            "scan_to_map_median_err_mm": None,
            "scan_to_map_p90_err_mm": None,
            "scan_hit_within_6cm_pct": None,
        }
    dist_px = ndimage.distance_transform_edt(~occ_mask)
    dist_m = dist_px * res
    h, w = occ_mask.shape

    times, xs, ys, yaws = [], [], [], []
    with open(traj_csv_path, "r", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            times.append(float(row["sim_time_s"]))
            xs.append(float(row["map_x"]))
            ys.append(float(row["map_y"]))
            yaws.append(float(row["map_yaw"]))
    if len(times) < 2:
        return {
            "scan_to_map_median_err_mm": None,
            "scan_to_map_p90_err_mm": None,
            "scan_hit_within_6cm_pct": None,
        }
    t_arr = np.array(times, dtype=np.float64)
    x_arr = np.array(xs, dtype=np.float64)
    y_arr = np.array(ys, dtype=np.float64)
    yaw_u = np.unwrap(np.array(yaws, dtype=np.float64))

    lx, ly, lyaw = _extract_laser_extrinsic_from_bag(bag_path)

    reader = rosbag2_py.SequentialReader()
    storage_opts = rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap")
    conv_opts = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader.open(storage_opts, conv_opts)
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/scan"]))

    errs_m: List[np.ndarray] = []
    scan_idx = 0
    while reader.has_next():
        _topic, data, _t = reader.read_next()
        scan_idx += 1
        if (scan_idx - 1) % max(1, stride) != 0:
            continue
        msg = deserialize_message(data, LaserScan)
        st = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if st < t_arr[0] or st > t_arr[-1]:
            continue
        bx = float(np.interp(st, t_arr, x_arr))
        by = float(np.interp(st, t_arr, y_arr))
        byaw = float(np.interp(st, t_arr, yaw_u))

        cb, sb = math.cos(byaw), math.sin(byaw)
        sx = bx + cb * lx - sb * ly
        sy = by + sb * lx + cb * ly
        syaw = byaw + lyaw

        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment + syaw
        eff_max = min(msg.range_max, max_range_m) if max_range_m > 0.0 else msg.range_max
        valid = np.isfinite(ranges) & (ranges >= max(0.12, msg.range_min)) & (ranges <= eff_max)
        if not valid.any():
            continue
        px_world = sx + ranges[valid] * np.cos(angles[valid])
        py_world = sy + ranges[valid] * np.sin(angles[valid])
        cols = np.floor((px_world - origin_x) / res).astype(np.int32)
        rows = h - 1 - np.floor((py_world - origin_y) / res).astype(np.int32)
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        if inside.any():
            errs_m.append(dist_m[rows[inside], cols[inside]])

    if not errs_m:
        return {
            "scan_to_map_median_err_mm": None,
            "scan_to_map_p90_err_mm": None,
            "scan_hit_within_6cm_pct": None,
        }
    all_err = np.concatenate(errs_m)
    return {
        "scan_to_map_median_err_mm": round(float(np.median(all_err) * 1000.0), 1),
        "scan_to_map_p90_err_mm": round(float(np.percentile(all_err, 90.0) * 1000.0), 1),
        "scan_hit_within_6cm_pct": round(float(np.mean(all_err <= 0.06) * 100.0), 2),
    }
