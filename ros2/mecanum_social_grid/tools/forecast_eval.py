"""Compare forecasters offline on the same people, frames and tracker. No ROS graph, GPU or robot.

forecast_eval.py                               synthetic walks, test seeds. NOT a result about real people
forecast_eval.py --source fused                the same walks after an EKF like the one of the fusion
forecast_eval.py --data raw.csv --split test   recorded raw detections

CSV columns: recording, person, stamp_ns, x, y, split (train, val or test), in odom metres. Optional: sxx, sxy, syy
(measurement covariance) and gt_x, gt_y (reference position). Without a reference, later measurements are the truth,
so their noise is part of every error. Use raw detections, or --filtered for positions exported from the fusion.
"""

import argparse
import csv
from collections import defaultdict
from dataclasses import dataclass, replace
from pathlib import Path
import sys

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from imm_core import Config, Imm
from stgcnn_core import STEP_NS, ConstantVelocity
from tracking import MAX_GAP_NS, Tracker

SECOND = 10**9
AHEAD = np.arange(1, 13) * STEP_NS
KINDS = ("straight", "left", "right", "stop", "gap")
NOISES = (.05, .10)
# Separate random streams, so tuning on val never sees a walk that test reports.
SEEDS = {"val": 1, "test": 2}


@dataclass(frozen=True)
class Scene:
    """One person. frames holds (ns, xy, covariance), with xy None when the detector missed the frame."""

    name: str
    kind: str
    frames: list
    stamps: np.ndarray  # reference track
    reference: np.ndarray
    sigma: float = 0.0
    event: tuple | None = None  # ns, start and end of the turn or stop
    filtered: bool = False
    max_gap: int = MAX_GAP_NS

    def truth(self, t):
        t = np.asarray(t) - self.stamps[0]
        since = self.stamps - self.stamps[0]
        return np.stack([np.interp(t, since, self.reference[:, k]) for k in (0, 1)], -1)

    def usable(self, t):
        """The reference covers 0.4 s before t and 1.2 s after it without a long hole."""
        a, b = t - 4 * STEP_NS, t + AHEAD[-1]
        if a < self.stamps[0] or b > self.stamps[-1]:
            return False
        i, j = np.searchsorted(self.stamps, a, "right") - 1, np.searchsorted(self.stamps, b)
        return bool(np.diff(self.stamps[i:j + 1]).max() <= self.max_gap)


# Data

def synthetic(split, per_kind=20, noises=NOISES, rate=15.0):
    scenes = []
    for sigma in noises:
        for number, kind in enumerate(KINDS):
            for i in range(per_kind):
                rng = np.random.default_rng([SEEDS[split], round(sigma * 1000), number, i])
                scenes.append(synthetic_walk(rng, kind, sigma, rate, f"{kind}-{round(sigma * 100)}cm-{i}"))
    return scenes


def synthetic_walk(rng, kind, sigma, rate, name):
    motion = rng.choice(["straight", "left", "right"]) if kind == "gap" else kind
    start = rng.uniform(1.3, 2.0)
    length = {"left": rng.uniform(.5, 1.2), "right": rng.uniform(.5, 1.2), "stop": rng.uniform(.1, .4)}.get(motion, 0)
    fine = np.arange(0, 4.6, .005)
    done = np.clip((fine - start) / max(length, 1e-9), 0, 1)
    speed = rng.uniform(.7, 1.4) * (1 - done if motion == "stop" else np.ones_like(fine))
    heading = rng.uniform(-np.pi, np.pi) + {"left": 1, "right": -1}.get(motion, 0) * np.pi / 2 * done
    velocity = speed[:, None] * np.stack([np.cos(heading), np.sin(heading)], 1)
    xy = rng.uniform(-2, 2, 2) + np.vstack([[0, 0], np.cumsum((velocity[1:] + velocity[:-1]) / 2 * .005, 0)])
    stamps = SECOND + np.round(fine * SECOND).astype(np.int64)
    scene = Scene(name, kind, [], stamps, xy, sigma,
                  tuple(SECOND + int(v * SECOND) for v in (start, start + length)) if length else None)
    lost = start + rng.uniform(-.1, .4) if kind == "gap" else np.inf
    frames = []
    for k in range(int(4.5 * rate)):
        t = k / rate + rng.uniform(0, .02)
        stamp, noisy = SECOND + round(t * SECOND), rng.normal(0, sigma, 2)
        seen = not lost <= t < lost + .3
        frames.append((stamp, scene.truth(stamp) + noisy if seen else None, np.eye(2) * sigma**2))
    return replace(scene, frames=frames)


def fuse(scene, passes=1):
    """Replace raw detections by the output of the fusion's EKF (2 m/s^2, constant velocity).

    passes=2 is what a person seen by LiDAR gets: the LiDAR tracker is such a filter too, before the fusion.
    """
    frames = scene.frames
    for number in range(passes):
        state = cov = last = None
        result = []
        for t, xy, r in frames:
            if xy is None:
                result.append((t, None, r))
                continue
            r = r if number == 0 else np.maximum(r, np.eye(2) * .05**2)  # lidar_pos_std_floor_m
            if state is None:
                state, cov = np.r_[xy, 0, 0], np.diag([.18**2, .18**2, 1.2**2, 1.2**2])
            else:
                dt = (t - last) * 1e-9
                f, g = np.eye(4), np.vstack([np.eye(2) * dt**2 / 2, np.eye(2) * dt])
                f[:2, 2:] = np.eye(2) * dt
                state, cov = f @ state, f @ cov @ f.T + 2.0**2 * g @ g.T
                k = np.linalg.solve(cov[:2, :2] + r, cov[:2]).T
                a = np.eye(4)
                a[:, :2] -= k
                state, cov = state + k @ (xy - state[:2]), a @ cov @ a.T + k @ r @ k.T
            last = t
            result.append((t, state[:2].copy(), cov[:2, :2].copy()))
        frames = result
    return replace(scene, frames=frames, filtered=True)


def load_csv(path, split, filtered=False):
    """Only rows of this split are parsed. The others are read to check that no recording is in two splits."""
    rows, splits = defaultdict(list), defaultdict(set)
    with open(path, newline="") as handle:
        reader = csv.DictReader(handle)
        if missing := {"recording", "person", "stamp_ns", "x", "y", "split"} - set(reader.fieldnames or ()):
            raise ValueError(f"{path} lacks columns: {', '.join(sorted(missing))}. Each recording needs a split")
        for row in reader:
            splits[row["recording"]].add(row["split"])
            if row["split"] == split:
                rows[f"{row['recording']}/{row['person']}"].append(row)
    if mixed := sorted(name for name, found in splits.items() if len(found) > 1):
        raise ValueError(f"Recordings in more than one split: {', '.join(mixed)}")
    if not rows:
        raise ValueError(f"{path} has no rows with split={split}")
    scenes = []
    for name, group in rows.items():
        group.sort(key=lambda row: int(row["stamp_ns"]))
        stamps = np.array([int(row["stamp_ns"]) for row in group], np.int64)

        def columns(*names):
            return np.array([[float(row[n]) for n in names] for row in group])
        xy = columns("x", "y")
        reference = columns("gt_x", "gt_y") if group[0].get("gt_x") else xy
        cov = columns("sxx", "sxy", "sxy", "syy").reshape(-1, 2, 2) if group[0].get("sxx") else [None] * len(group)
        if not np.isfinite(xy).all() or not np.isfinite(reference).all() or (np.diff(stamps) <= 0).any():
            raise ValueError(f"{name} needs finite positions and one row per time")
        scenes.append(Scene(name, "recorded", list(zip(stamps.tolist(), xy, cov)), stamps, reference, filtered=filtered))
    return scenes


# Replay through the tracker of the node

def tracker_for(scene):
    tracker = Tracker()
    tracker.filtered = scene.filtered
    return tracker


def step(tracker, t, xy, r):
    """One frame. Returns the history of the person if it is long enough, also across missed frames."""
    tracker.noise = None if r is None else lambda _: r
    ready, warm = tracker.step(t, np.zeros(2) if xy is None else xy, [] if xy is None else [xy])
    # A bad match can start a second ID for the same person. Follow the latest one.
    latest = max(tracker.tracks, key=lambda k: (tracker.tracks[k].samples[-1][0], int(k)), default=None)
    return {k: h for k, h in ready.items() if k == latest}, warm


class Frame:
    """What a tracker shows a stateful model, for many separate people at once."""

    def __init__(self, filtered):
        self.filtered, self.measurements, self.known = filtered, [], set()


@dataclass
class Windows:
    scene: np.ndarray
    t: np.ndarray
    history: np.ndarray
    truth: np.ndarray
    group: np.ndarray  # straight, turn or other, from the reference track
    rounds: list  # per frame number: measurements, known IDs, window rows and their IDs
    filtered: bool


def motion_group(scene, t):
    """Angle between the last 0.4 s and the next 1.2 s, as in the project's Full52 report: straight up to 15 degrees."""
    past, now, future = scene.truth(np.array([t - 4 * STEP_NS, t, t + AHEAD[-1]]))
    a, b = now - past, future - now
    if np.linalg.norm(a) < .12 or np.linalg.norm(b) < .36:
        return "other"
    angle = np.degrees(np.arctan2(a[0] * b[1] - a[1] * b[0], a @ b))
    return "straight" if abs(angle) <= 15 else "turn"


def replay(scenes):
    if len({s.filtered for s in scenes}) != 1:
        raise ValueError("Replay raw and filtered scenes separately")
    rows, rounds = [], defaultdict(lambda: ([], set(), [], []))
    for i, scene in enumerate(scenes):
        tracker = tracker_for(scene)
        for k, (t, xy, r) in enumerate(scene.frames):
            ready, _ = step(tracker, t, xy, r)
            measurements, known, window, keys = rounds[k]
            measurements += [(f"{i}/{key}", *rest) for key, *rest in tracker.measurements]
            known |= {f"{i}/{key}" for key in tracker.known}
            if ready and scene.usable(t):
                (key, history), = ready.items()
                window.append(len(rows))
                keys.append(f"{i}/{key}")
                rows.append((i, t, history, scene.truth(t + AHEAD), motion_group(scene, t)))
    if not rows:
        raise ValueError("No window has 0.7 s of history and 1.2 s of future")
    scene, t, history, truth, group = zip(*rows)
    return Windows(np.array(scene), np.array(t), np.array(history), np.array(truth), np.array(group),
                   [rounds[k] for k in sorted(rounds)], scenes[0].filtered)


# Forecasts and scores

def predict_imm(imm, windows, covariance=False):
    """The node's own calls, observe() then people(), for every person at once."""
    frame = Frame(windows.filtered)
    out = np.empty((len(windows.t), 12, 2), np.float32)
    spread = np.empty((len(windows.t), 12, 2, 2))
    for frame.measurements, frame.known, rows, keys in windows.rounds:
        imm.observe(frame)
        if rows:
            out[rows] = imm.people(keys, None, windows.t[rows])
            spread[rows] = imm.covariance
    return (out, spread) if covariance else out


def predict(name, windows, config):
    if name == "imm":
        return predict_imm(Imm(config), windows)
    if name in ("cv8", "imm8"):
        return (ConstantVelocity() if name == "cv8" else Imm(config))(windows.history)
    if name == "full52":
        from stgcnn_core import Predictor as load
    else:
        from tutr_core import Tutr as load
    model = load(PKG / "model" / {"full52": "stgcnn.onnx", "tutr": "tutr.onnx"}[name], backend="cpu")
    # One person per call: people of different scenes must not become neighbours.
    return np.concatenate([model(h[None]) for h in windows.history])


def hold(paths, windows):
    """Same rule as forecast(): someone who moved less than 8 cm stays where they are."""
    still = np.linalg.norm(np.ptp(windows.history, axis=1), axis=1) < .08
    return np.where(still[:, None, None], windows.history[:, -1:], paths)


def errors(paths, windows):
    return np.linalg.norm(paths - windows.truth, axis=-1)


def scores(e):
    """ADE, FDE and P90 FDE in cm, rows of errors at the 12 points."""
    return 100 * e.mean(), 100 * e[:, -1].mean(), 100 * np.percentile(e[:, -1], 90)


def table(title, selections, results):
    print(f"\n{title}\n{'':26}{'windows':>8}" + "".join(f"{name:>22}" for name in results))
    for label, rows in selections:
        if rows.any():
            cells = "".join("{:>22}".format("{:.1f} / {:.1f} / {:.1f}".format(*scores(e[rows]))) for e in results.values())
            print(f"{label:26}{rows.sum():8d}{cells}")


def compare(scenes, models, config):
    windows = replay(scenes)
    results = {name: errors(hold(predict(name, windows, config), windows), windows) for name in models}
    print("ADE / FDE at 1.2 s / P90 FDE in cm")
    sigma = np.array([s.sigma for s in scenes])[windows.scene]
    kind = np.array([s.kind for s in scenes])[windows.scene]
    if scenes[0].kind != "recorded":
        event = np.array([s.event is not None and s.event[0] <= t <= s.event[1] + SECOND // 2
                          for s, t in ((scenes[i], t) for i, t in zip(windows.scene, windows.t))])
        for noise in sorted(set(sigma)):
            at = sigma == noise
            table(f"Noise {100 * noise:.0f} cm, all windows", [(k, at & (kind == k)) for k in KINDS], results)
            table(f"Noise {100 * noise:.0f} cm, from the start of the turn or stop to 0.5 s after it",
                  [(k, at & event & (kind == k)) for k in KINDS], results)
    table("By motion, from the reference track", [(g, windows.group == g) for g in ("straight", "turn", "other")]
          + [("all", np.ones(len(windows.t), bool))], results)
    if "imm" in models:
        paths, covariance = predict_imm(Imm(config), windows, covariance=True)
        d = (windows.truth - paths)[:, [5, 11]]
        inside = np.einsum("nki,nkij,nkj->nk", d, np.linalg.inv(covariance[:, [5, 11]]), d) < 5.991
        print("\nIMM covariance: the true position is inside the 95 % ellipse for "
              "{:.0f} % (0.6 s) and {:.0f} % (1.2 s) of windows".format(*100 * inside.mean(0)))


def load_config(path):
    return Config.load(yaml.safe_load(Path(path).read_text()))


def add_data_arguments(parser, splits):
    parser.add_argument("--data", type=Path, help="CSV of recorded detections. Default: synthetic walks")
    parser.add_argument("--split", choices=splits, default=splits[0])
    parser.add_argument("--filtered", action="store_true", help="the CSV holds positions of the fusion, not raw detections")
    parser.add_argument("--source", choices=["raw", "fused", "lidar"], default="raw",
                        help="synthetic: raw detections, after one EKF (camera), or after two (LiDAR people)")
    parser.add_argument("--per-kind", type=int, default=40, help="synthetic walks per motion and noise level")
    parser.add_argument("--config", type=Path, default=PKG / "config/imm.yaml")


def scenes_from(args):
    if args.data:
        print(f"Recorded data: {args.data}, split {args.split}, {'fused' if args.filtered else 'raw'} positions")
        return load_csv(args.data, args.split, args.filtered)
    print(f"SYNTHETIC walks, {args.split} seeds, {args.source}. This is NOT a result about real people.")
    scenes = synthetic(args.split, args.per_kind)
    return scenes if args.source == "raw" else [fuse(s, {"fused": 1, "lidar": 2}[args.source]) for s in scenes]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_data_arguments(parser, ["test", "val"])
    parser.add_argument("--models", nargs="+", default=["cv8", "full52", "imm"],
                        choices=["cv8", "full52", "tutr", "imm", "imm8"], help="imm8: IMM on the 8 points only")
    args = parser.parse_args()
    compare(scenes_from(args), args.models, load_config(args.config))
