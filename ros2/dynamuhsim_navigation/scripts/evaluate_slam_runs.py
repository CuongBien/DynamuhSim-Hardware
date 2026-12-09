#!/usr/bin/env python3
"""Evaluate and compare one or more E08.6C offline SLAM run directories."""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from typing import Dict, List, Optional

import numpy as np
import yaml

from dynamuhsim_control.slam_metrics import (
    compute_corridor_map_metrics,
    compute_scan_to_map_metrics,
    compute_trajectory_metrics,
    load_occupancy_map,
)


def recorded_scan_count(bag_path: str) -> int | None:
    path = os.path.join(bag_path, "metadata.yaml")
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as fh:
        metadata = yaml.safe_load(fh)["rosbag2_bagfile_information"]
    return next((entry["message_count"] for entry in metadata["topics_with_message_count"]
                 if entry["topic_metadata"]["name"] == "/scan"), None)


def frontend_metrics(run_dir: str) -> dict:
    path = os.path.join(run_dir, "adaptive_odometry.csv")
    if not os.path.isfile(path):
        return {}
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        return {"samples": 0}
    xy = np.array([[float(row["x"]), float(row["y"])] for row in rows])
    yaw = np.unwrap([float(row["yaw"]) for row in rows])
    obs = np.array([[float(row[f"observability_{i}"]) for i in range(3)] for row in rows])
    cov = np.array([
        [float(row[f"cov_{a}{b}"]) for a in ("x", "y", "yaw") for b in ("x", "y", "yaw")]
        for row in rows
    ]).reshape(-1, 3, 3)
    measured = np.array([int(row["inliers"]) > 0 for row in rows])
    matched = sum(row["status"] == "matched" for row in rows)
    data = {
        "samples": len(rows),
        "path_length_m": round(float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()), 4),
        "end_to_start_m": round(float(np.linalg.norm(xy[-1] - xy[0])), 4),
        "end_to_start_yaw_deg": round(float(np.degrees((yaw[-1] - yaw[0] + np.pi) % (2*np.pi) - np.pi)), 3),
        "fallback_pct": round(100 * (len(rows) - matched - 1) / max(1, len(rows) - 1), 2),
        "weak_geometry_pct": round(100 * float((obs[measured].min(axis=1) < 0.5).mean()), 2) if measured.any() else None,
        "vo_prior_pct": round(100 * sum(row["prior"] == "vo_prior" for row in rows) / max(1, len(rows) - 1), 2),
        "max_xy_std_m": round(float(np.sqrt(np.maximum(0, np.linalg.eigvalsh(cov[:, :2, :2]))).max()), 4),
    }
    for key in ("compute_ms", "wall_queue_ms", "replay_lag_ms"):
        data[f"{key}_p95"] = round(float(np.percentile([float(row[key]) for row in rows], 95)), 3)
    return data


def evaluate_run_dir(
    run_dir: str,
    bag_override: str = "",
    scan_stride: int = 10,
) -> Dict[str, object]:
    """Compute full relative evaluation metrics for one offline SLAM run directory."""
    map_yaml = os.path.join(run_dir, "map.yaml")
    traj_csv = os.path.join(run_dir, "trajectory.csv")
    stats_json = os.path.join(run_dir, "runtime_stats.json")
    cfg_json = os.path.join(run_dir, "run_config.json")

    run_cfg = {}
    if os.path.exists(cfg_json):
        with open(cfg_json, "r", encoding="utf-8") as fh:
            run_cfg = json.load(fh)

    runtime_stats = {}
    if os.path.exists(stats_json):
        with open(stats_json, "r", encoding="utf-8") as fh:
            runtime_stats = json.load(fh)

    occ_mask, free_mask, res, _ox, _oy, occ_xy = load_occupancy_map(map_yaml)
    map_metrics = compute_corridor_map_metrics(occ_mask, free_mask, res, occ_xy)
    traj_metrics = (
        compute_trajectory_metrics(traj_csv) if os.path.exists(traj_csv) else {}
    )

    run_bag = str(run_cfg.get("bag", ""))
    bag_path = bag_override or run_bag
    max_range_m = float(run_cfg.get("scan_max_range", 0.0) or 0.0)
    scan_metrics: Dict[str, Optional[float]] = {}
    if bag_path and os.path.exists(bag_path) and os.path.exists(traj_csv):
        scan_metrics = compute_scan_to_map_metrics(
            bag_path, traj_csv, map_yaml, max_range_m=max_range_m, stride=scan_stride
        )

    result: Dict[str, object] = {
        "run_name": os.path.basename(os.path.abspath(run_dir)),
        "odom_mode": str(run_cfg.get("odom_mode", "bag")),
        "scan_max_range_m": max_range_m if max_range_m > 0 else "raw",
        "map_metrics": map_metrics,
        "trajectory_metrics": traj_metrics,
        "scan_to_map_metrics": scan_metrics,
        "runtime": {
            "wall_elapsed_s": runtime_stats.get("wall_elapsed_s"),
            "scan_msgs": runtime_stats.get("scan_msgs"),
            "pose_msgs": runtime_stats.get("pose_msgs"),
            "vo_raw_msgs": runtime_stats.get("vo_raw_msgs"),
            "vo_validated_msgs": runtime_stats.get("vo_validated_msgs"),
            "vo_accept_pct": runtime_stats.get("vo_accept_pct"),
            "cpu_pct_mean": (runtime_stats.get("slam_toolbox_cpu_pct") or {}).get("mean"),
            "cpu_pct_max": (runtime_stats.get("slam_toolbox_cpu_pct") or {}).get("max"),
            "rss_mb_max": (runtime_stats.get("slam_toolbox_rss_mb") or {}).get("max"),
        },
    }
    frontend = frontend_metrics(run_dir)
    if frontend:
        if run_bag and not (run_cfg.get("start_offset") or run_cfg.get("duration")):
            recorded = recorded_scan_count(run_bag)
            if recorded:
                frontend["recorded_scan_msgs"] = recorded
                frontend["scan_delivery_pct"] = round(100 * frontend["samples"] / recorded, 2)
        result["frontend"] = frontend
    for key, filename in (
        ("frontend_counts", "adaptive_stats.json"),
        ("rgbd_sync", "rgbd_sync_stats.json"),
        ("vo_replay", "vo_replay_stats.json"),
    ):
        path = os.path.join(run_dir, filename)
        if os.path.isfile(path):
            with open(path, encoding="utf-8") as fh:
                result[key] = json.load(fh)
    with open(os.path.join(run_dir, "metrics.json"), "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    return result


def format_markdown_table(results: List[Dict[str, object]]) -> str:
    """Render a compact Markdown comparison table across runs."""
    headers = [
        "Run",
        "OdomMode",
        "MaxRange",
        "WallRMS(m)",
        "DupFrac",
        "DupP95(m)",
        "WidthStd(m)",
        "LoopRes(m)",
        "HeadingMod180(deg)",
        "ScanHit<=6cm(%)",
        "VOAcc%",
        "CPU%(mean)",
        "RAM(MB)",
    ]
    adaptive = any(r.get("frontend") for r in results)
    if adaptive:
        headers.extend(("FrontendEnd(m)", "Fallback%", "WeakGeometry%", "VO prior%", "FrontendP95(ms)"))
    lines = ["| " + " | ".join(headers) + " |", "| " + " | ".join(["---"] * len(headers)) + " |"]
    for r in results:
        mm = r.get("map_metrics", {})
        tm = r.get("trajectory_metrics", {})
        sm = r.get("scan_to_map_metrics", {})
        rt = r.get("runtime", {})
        vals = [
            str(r.get("run_name", "")),
            str(r.get("odom_mode", "")),
            str(r.get("scan_max_range_m", "")),
            str(mm.get("wall_straightness_rms_m")),
            str(mm.get("duplicate_wall_slice_frac")),
            str(mm.get("duplicate_wall_sep_p95_m")),
            str(mm.get("corridor_width_std_m")),
            str(tm.get("loop_closure_residual_m")),
            str(tm.get("heading_end_vs_start_mod180_deg")),
            str(sm.get("scan_hit_within_6cm_pct")),
            str(rt.get("vo_accept_pct")),
            str(rt.get("cpu_pct_mean")),
            str(rt.get("rss_mb_max")),
        ]
        if adaptive:
            frontend = r.get("frontend", {})
            vals.extend(str(frontend.get(k, "—")) for k in (
                "end_to_start_m", "fallback_pct", "weak_geometry_pct", "vo_prior_pct", "compute_ms_p95",
            ))
        lines.append("| " + " | ".join(vals) + " |")
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Evaluate E08.6C SLAM runs with relative geometric & scan metrics."
    )
    parser.add_argument(
        "run_dirs", nargs="+", help="One or more run output directories containing map.yaml."
    )
    parser.add_argument("--bag", default="", help="Optional bag path override.")
    parser.add_argument("--stride", type=int, default=10, help="Scan sampling stride.")
    parser.add_argument("--json-out", default="", help="Optional path to save summary JSON.")
    args = parser.parse_args(argv)

    results = [
        evaluate_run_dir(d, bag_override=args.bag, scan_stride=args.stride)
        for d in args.run_dirs
    ]
    print(format_markdown_table(results))
    if args.json_out:
        with open(args.json_out, "w", encoding="utf-8") as fh:
            json.dump(results, fh, indent=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
