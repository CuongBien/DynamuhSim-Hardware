"""Meet people in closed loop: real tracker, networks, critic and Jazzy MPPI. No driver or cmd_vel.

ROS_DOMAIN_ID=112 python check_social_loop.py /path/to/social_loop [--csv results.csv] [--backend cpu]
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

import numpy as np
import yaml
from rclpy.serialization import serialize_message
from std_msgs.msg import Header
from dynamuhsim_control.motion_config import apply_strafe_policy
from dynamuhsim_control.social import DEFAULT_WEIGHT, PLANNERS, add_social_critic

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from gst_core import GstPredictor
from stgcnn_core import FULL52, GST, DualPredictor, Predictor, forecast
from stgcnn_node import dual_forecast, grid_message, predictive_tracks, promote
from tracking import Tracker

AGE = 0.13  # median grid age measured on the robot
STEPS = 130  # 6.5 s at 20 Hz


def aside(side, start, speed=0.5, width=0.6):
    return lambda t: side * min(width, speed * max(0.0, t - start))


# Robot starts at x=0 and drives along +x at 0.4 m/s. +y is the robot's left.
SCENES = {
    "face_left": (lambda t: (2.0, aside(1, 0.5)(t)), 1),
    "face_right": (lambda t: (2.0, aside(-1, 0.5)(t)), -1),
    "walk_left": (lambda t: (4.0 - 0.8 * t, aside(1, 1.7)(t)), 1),
    "walk_right": (lambda t: (4.0 - 0.8 * t, aside(-1, 1.7)(t)), -1),
    "walk_straight": (lambda t: (4.0 - 0.8 * t, 0.0), 0),
    "cross": (lambda t: (1.4, -1.9 + 0.7 * t), 1),
}


def record(path, predictor, position, seed):
    joint = predictor.profile.joint
    rng, tracker = np.random.default_rng(seed), Tracker(predictor.profile.history_ns)
    center, last = np.array([1.5, 0.0]), None
    with path.open("wb") as handle:
        handle.write(struct.pack("<Id", STEPS, AGE))
        for k in range(-60, STEPS):
            if k % 2 == 0:  # the forecaster publishes at 10 Hz
                stamp = 10_000_000_000 + k * 50_000_000
                seen = np.array(position(k * 0.05 - AGE)) + rng.normal(0, 0.03, 2)
                ready, warm = tracker.step(stamp, center, [seen])
                if predictor.profile is GST:
                    ready, warm = promote(tracker, stamp, ready, warm)
                if joint:
                    paths, covs, _, messages = dual_forecast(predictor, tracker, stamp, ready, warm)
                    origin, costs, _ = predictor.raster(center, paths, covs)
                else:
                    paths, _ = forecast(predictor, ready, warm)
                    origin, costs, _ = predictor.raster(center, paths)
                    messages = predictive_tracks(ready, warm, {}, paths)
                grid = grid_message(Header(frame_id="odom"), origin, costs, predictor.profile.step_ns)
                grid.forecasts = messages
                last = serialize_message(grid)
            if k >= 0:
                handle.write(struct.pack("<ddI", *map(float, position(k * 0.05)), len(last)) + last)


def drive(binary, folder, name, mode, frames, domain):
    cfg = yaml.safe_load((PKG.parent / "dynamuhsim_navigation/config/nav2_mecanum.yaml").read_text())
    apply_strafe_policy(cfg, True)
    add_social_critic(cfg, 0.0 if mode == "off" else DEFAULT_WEIGHT, "predictive", horizons=PLANNERS.get(mode))
    mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    mppi["SocialGridCritic"]["topic"] = "/test/social_grid"
    mppi["visualize"] = False
    params = folder / f"{name}-{mode}.yaml"
    params.write_text(yaml.safe_dump({"social_loop": {"ros__parameters": {"FollowPath": mppi}}}))
    env = {**os.environ, "ROS_DOMAIN_ID": str(domain), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    run = subprocess.run([binary, str(frames), "--ros-args", "--params-file", str(params), "--log-level", "warn"],
                         stdout=subprocess.PIPE, text=True, timeout=40, check=True, env=env)
    return [line.split()[1:] for line in run.stdout.splitlines() if line.startswith("STEP ")]


def summarize(rows, side):
    v = np.array([[float(x) for x in row[:8]] for row in rows])
    gap = np.hypot(v[:, 1] - v[:, 6], v[:, 2] - v[:, 7])
    i = int(gap.argmin())
    # Two questions when the person steps to one side. Strict: is the robot on the other side of
    # its route when they pass? Weaker: how far did it move that way after the step began? With
    # 0.25 m/s sideways it cannot always undo a lean to the wrong side in time.
    moved = v[i, 2] - v[max(0, int(np.argmax(np.abs(v[:, 7]) > 0.1)) if side else 0), 2]
    ms = [float(row[11]) for row in rows]
    return {"gap": gap[i], "robot_y": v[i, 2], "opposite": bool(side * v[i, 2] < -0.05) if side else None, "away": -side * moved,
            "x": v[-1, 1], "slowest": v[:, 4].min(), "ms": float(np.percentile(ms, 95)),
            "actions": sorted({row[8] for row in rows})}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary")
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--backend", default="cpu", choices=["cpu", "tensorrt"])
    parser.add_argument("--modes", default="off,v3,v4,gst")
    parser.add_argument("--scenes", default=",".join(SCENES))
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    domain = int(os.getenv("ROS_DOMAIN_ID", "0"))
    if domain <= 0:
        raise SystemExit("Use an unused ROS_DOMAIN_ID")
    modes, scenes = args.modes.split(","), args.scenes.split(",")
    if unknown := set(modes) - {"off", "v3", "v4", "gst"}:
        parser.error(f"unknown modes {sorted(unknown)}")
    full = Predictor(PKG / "model" / FULL52.filename, args.backend)
    predictors = {"v4": DualPredictor(PKG / "model", args.backend), "gst": GstPredictor(PKG / "model", args.backend)}
    table, failures = [], []
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(2) as pool:
        folder, jobs = Path(tmp), {}
        for name in scenes:
            for mode in modes:
                frames = folder / f"{name}-{mode}.bin"
                record(frames, predictors.get(mode, full), SCENES[name][0], args.seed)
                jobs[name, mode] = pool.submit(drive, args.binary, folder, name, mode, frames, 1 + (domain + len(jobs)) % 200)
        for (name, mode), job in jobs.items():
            rows = job.result()
            s = summarize(rows, SCENES[name][1])
            print(f"{name:14s} {mode:4s} closest {s['gap']:.2f} m  robot_y {s['robot_y']:+.2f}  "
                  f"opposite {'-' if s['opposite'] is None else 'YES' if s['opposite'] else 'no':3s}  away {s['away']:+.2f}  "
                  f"x_end {s['x']:.2f}  min_v {s['slowest']:.2f}  p95 {s['ms']:.0f} ms  {','.join(s['actions'])}", flush=True)
            table += [[name, mode, *row] for row in rows]
            if mode in predictors and (s["gap"] < 0.45 or s["opposite"] is False and s["away"] < 0.1 and name != "cross"):
                failures.append(f"{mode} {name}")
    if args.csv:
        head = "scene,mode,t,x,y,yaw,vx,vy,person_x,person_y,action,conflict,person_left,mppi_ms"
        args.csv.write_text("\n".join([head, *(",".join(row) for row in table)]) + "\n")
    if failures:
        raise SystemExit(f"Failed: {failures}")


if __name__ == "__main__":
    main()
