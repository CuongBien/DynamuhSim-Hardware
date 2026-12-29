"""Score the models of the robot on whole days of THÖR-MAGNI. Every window of every session, true positions, no simulated sensor.

    python score_thor.py FOLDER Social-Implicit Social-STGCNN [--split val|test]

The networks run through the code of the robot (scripts/), each with the history it needs: 0.7 s at 10 Hz and 2.8 s at
0.4 s. None of them has seen the people of the validation and test days. Intervals resample whole sessions, because
people of one session move alike. Open the test day once, after every choice is made.
Writes thor_SPLIT.csv into FOLDER.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from pathlib import Path

import numpy as np

import score
import standard
from score import PKG, T

CHI80 = -2 * np.log(.2)
GROUPS = ("complete", "partly", "seen 2 or 3 steps", "straight", "turning")


# Each model: positions N x 29 x 2 at 10 Hz with NaN to displacements N x 12 x 2 and covariances or None.

def coarse(run):
    return lambda fine: (run(fine[:, ::4]), None)


def recent(fine):
    """The last 0.7 s and its velocity as in the node, extended backwards where the person was not there yet."""
    from tracking import extended, recent_motion

    near = np.stack([extended([(int(k) * 10**8, h[k]) for k in np.flatnonzero(np.isfinite(h).all(1))], 10**8) for h in fine.astype(float)])
    motion = [recent_motion(h) for h in near]
    return near, np.array([v for v, _ in motion]), np.array([t for _, t in motion])


def joint(name):
    from stgcnn_core import DualPredictor, PROFILES

    predict = DualPredictor(PKG / "model", "cpu", profile=PROFILES[name])

    def run(fine):
        near, velocity, turning = recent(fine)
        path, cov, _ = predict(near, score.extended(fine[:, ::4]).astype(float), velocity, turning)
        return path[:, 4::4] - near[:, -1:], cov[:, 4::4]
    return run


def gst():
    from gst_core import GstPredictor

    predict = GstPredictor(PKG / "model", "cpu")

    def run(fine):
        near, velocity, _ = recent(fine)
        path, cov, _ = predict.people(near, fine[:, ::4], np.isfinite(fine[:, ::4]).all(-1), velocity, np.zeros(len(fine)))
        return path[:, 4::4] - near[:, -1:], cov[:, 4::4]
    return run


def tenth(name):
    """Networks with 1.2 s in steps of 0.1 s. NaN later."""
    from ros_predictor import MODELS
    from stgcnn_core import PROFILES

    predict = MODELS[PROFILES[name].model](PKG / "model" / PROFILES[name].filename, "cpu")

    def run(fine):
        near, _, _ = recent(fine)
        out = np.full((len(fine), 12, 2), np.nan)
        out[:, :3] = predict(near.astype(np.float32))[:, 3::4] - near[:, -1:]
        return out, None
    return run


def models(implicit, stgcnn):
    return {"constant velocity": lambda: coarse(score.straight), "Social-STGCNN": lambda: coarse(score.stgcnn(stgcnn, "eth")),
            "Social-Implicit": lambda: coarse(score.implicit(implicit, "eth")), "Full52": lambda: tenth("full52"), "TUTR": lambda: tenth("tutr"),
            "V4 (dual)": lambda: joint("dual"), "near_far": lambda: joint("near_far"), "GST": gst}


def windows(r):
    for start in range(0, r.xy.shape[1] - 76, 4):
        fine, future = r.xy[:, start:start + 29], r.xy[:, start + 32:start + 77:4]
        # Somebody counts when the last 0.4 s are complete and the whole future is known.
        use = np.isfinite(fine[:, -5:]).all((1, 2)) & np.isfinite(future).all((1, 2))
        if use.any():
            h = fine[use].copy()
            for row in h:  # only the unbroken end, as a tracker keeps it
                known = np.isfinite(row).all(1)
                row[:29 - np.argmin(np.r_[known[::-1], False]) if not known.all() else 0] = np.nan
            yield h, future[use]


def job(task):
    import torch

    torch.set_num_threads(1)
    folder, name, model, args = task
    r = next(r for r in standard.load(folder / "standard.npz") if r.dataset == "thor_magni" and r.name == name)
    run, rows = models(*args)[model](), []
    for fine, future in windows(r):
        path, cov = run(fine)
        e = future - fine[:, -1:] - path
        inside = np.full(e.shape[:2], np.nan)
        if cov is not None:
            inside = np.einsum("nki,nkij,nkj->nk", e, np.linalg.inv(cov), e) < CHI80
        steps = np.isfinite(fine[:, ::4]).all(-1).sum(1)
        moving = np.linalg.norm(fine[:, -1] - fine[:, -5], axis=1) > .12
        rows.append(np.c_[steps, score.turning(fine[:, ::4], future), moving, np.linalg.norm(e, axis=-1), inside])
    return name, model, np.concatenate(rows)


def pick(rows, group):
    return {"complete": rows[:, 0] == 8, "partly": rows[:, 0] < 8, "seen 2 or 3 steps": rows[:, 0] <= 3,
            "straight": (rows[:, 1] == 0) & (rows[:, 2] == 1), "turning": rows[:, 1] == 1}[group]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path)
    parser.add_argument("implicit", type=Path)
    parser.add_argument("stgcnn", type=Path)
    parser.add_argument("--split", choices=["val", "test"], default="val")
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    names = [r.name for r in standard.load(args.folder / "standard.npz") if r.dataset == "thor_magni" and r.split == args.split]
    tasks = [(args.folder, n, m, (args.implicit, args.stgcnn)) for m in models(None, None) for n in names]
    with ProcessPoolExecutor(args.workers) as pool:
        found = {(n, m): rows for n, m, rows in pool.map(job, tasks)}
    draw = np.random.default_rng(0).integers(0, len(names), (2000, len(names)))

    def interval(parts):
        total, count = np.array([p.sum() for p in parts]), np.array([len(p) for p in parts])
        return np.percentile(total[draw].sum(1) / np.maximum(1, count[draw].sum(1)), [2.5, 97.5])
    with open(args.folder / f"thor_{args.split}.csv", "w", newline="") as handle:
        out = csv.writer(handle)
        out.writerow(["model", "group", "people", "ADE", "FDE", *(f"error@{t:.1f}" for t in T), "FDE minus GST", "low", "high", *(f"inside80@{t:.1f}" for t in T)])
        for group in GROUPS:
            print(f"\n{group}: error in metres after 0.4 0.8 1.2 2.4 3.6 4.8 s, ADE, and FDE against GST with 95 % interval")
            for m in models(None, None):
                parts = [found[n, m][pick(found[n, m], group)] for n in names]
                rows = np.concatenate(parts)
                e, inside = rows[:, 3:15], rows[:, 15:]
                last = 14 if np.isfinite(rows[:, 14]).all() else 5  # networks for 1.2 s are compared there
                gap = [p[:, last] - found[n, "GST"][pick(found[n, "GST"], group)][:, last] for n, p in zip(names, parts)]
                low, high = interval(gap)
                out.writerow([m, group, len(rows), *np.round([e.mean(), e[:, -1].mean(), *e.mean(0), np.concatenate(gap).mean(), low, high, *inside.mean(0)], 4)])
                print(f"{m:20s}{len(rows):7d} ", " ".join(f"{x:5.2f}" for x in e.mean(0)[[0, 1, 2, 5, 8, 11]]), f"  ADE {e.mean():.2f}"
                      f"   {np.concatenate(gap).mean():+.3f} [{low:+.3f}, {high:+.3f}]" + (f"   in 80 % {np.round(inside.mean(0)[[2, 5, 11]], 2)}" if np.isfinite(inside).all() else ""))


if __name__ == "__main__":
    main()
