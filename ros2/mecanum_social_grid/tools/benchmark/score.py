"""Score forecasts on complete public test sets. Every window and every person counts once, nothing is sampled.

    python score.py FOLDER Social-Implicit Social-STGCNN CrowdNav_Prediction_AttnGraph     ETH/UCY leave-one-out, and SDD
    python score.py FOLDER --paper                         the last 20 % of each scene, as in Table I of the GST paper

One deterministic forecast per person, no best of 20. ADE is the mean distance over 4.8 s, FDE the distance after 4.8 s.
complete: seen in all eight steps, the tracks of the papers. partly: seen in the last two steps but not in all eight,
as the dataset has it. Networks that need eight steps get the missing ones extended backwards, as on the robot.
Writes scores.csv or paper.csv into FOLDER.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import importlib.util
from pathlib import Path
import sys

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
PKG = HERE.parents[1]
sys.path[:0] = [str(HERE), str(HERE.parent), str(PKG / "scripts")]
import gst_net
import standard
from train_gst import neighbourhoods

T = np.arange(1, 13) * .4


def extended(past):
    """Steps before the first one of the unbroken end, continued backwards at its mean velocity."""
    known = np.isfinite(past).all(-1)
    first = 8 - np.argmin(np.c_[known[:, ::-1], np.zeros(len(past), bool)], 1)
    one, k = np.arange(len(past)), np.arange(8)
    v = (past[:, -1] - past[one, first]) / np.maximum(7 - first, 1)[:, None]
    line = past[one, first][:, None] + v[:, None] * (k - first[:, None])[..., None]
    return np.where((k >= first[:, None])[..., None], past, line)


def upstream(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Each model: past N x 8 x 2 with NaN for unseen steps to N x 12 x 2 displacements from the last position.

def straight(past):
    return (past[:, -1] - past[:, -2])[:, None] * np.arange(1, 13)[:, None]


def stgcnn(checkout, scene):
    from stgcnn_core import graph

    net = upstream(checkout / "model.py", "stgcnn").social_stgcnn(n_stgcnn=1, n_txpcnn=5, input_feat=2, output_feat=5, seq_len=8, pred_seq_len=12, kernel_size=3)
    net.load_state_dict(torch.load(checkout / f"checkpoint/social-stgcnn-{scene}/val_best.pth", map_location="cpu", weights_only=True))
    net.eval()

    def run(past):
        v, a = graph(extended(past), 1.)
        with torch.no_grad():
            return net(torch.from_numpy(v), torch.from_numpy(a.astype(np.float32)))[0][0, :2].numpy().transpose(2, 1, 0).cumsum(1)
    return run


def implicit(checkout, scene):
    weights = torch.load(checkout / f"checkpoint/social-implicit-{scene}/val_best.pth", map_location="cpu", weights_only=True)
    cfg = upstream(checkout / "CFG.py", "cfg").CFG
    moved, torch.Tensor.cuda = torch.Tensor.cuda, lambda self: self
    try:
        net = upstream(checkout / "model.py", "implicit").SocialImplicit(bins=cfg["bins"], noise_weight=cfg["noise_weight_eth" if scene == "eth" else "noise_weight"]).double()
    finally:
        torch.Tensor.cuda = moved
    net.load_state_dict(weights)
    noise = torch.randn(100, 2, generator=torch.Generator().manual_seed(0))
    noise -= noise.mean(0)
    net.eval().noise.sample = lambda shape: noise

    def run(past):
        h = extended(past)
        v = torch.from_numpy(np.diff(h, axis=1, prepend=h[:, :1]).transpose(2, 1, 0)[None].astype(float))
        with torch.no_grad():
            return net(v, None, KSTEPS=100).mean(0).numpy().transpose(2, 1, 0).cumsum(1)
    return run


def gst(path):
    saved = torch.load(path, map_location="cpu", weights_only=False)  # written by train_gst.py
    net = gst_net.Gst(sparse=saved["sparse"])
    net.load_state_dict(saved["weights"])
    net.eval()

    def run(past):
        out = np.empty((len(past), 12, 2), np.float32)
        for g in neighbourhoods(past[:, -1]):
            seen = np.isfinite(past[g]).all(-1)
            h = np.nan_to_num(past[g] - past[g, -1].mean(0)).astype(np.float32)
            with torch.no_grad():
                out[g] = net(torch.from_numpy(h.transpose(1, 0, 2)[None].copy()), torch.from_numpy(seen.T[None].astype(np.float32)))[0, ..., :2].cumsum(0).numpy().transpose(1, 0, 2)
        return out
    return run


def crowdnav(checkout):
    """The authors' 1.25 s in steps of 0.25 s, from positions interpolated between the 0.4 s of the dataset. NaN later."""
    net, at = gst_net.crowdnav(checkout), 7 - np.arange(4, -1, -1) * .25 / .4
    low = np.minimum(at.astype(int), 6)
    u = (at - low)[None, :, None]

    def run(past):
        fine = past[:, low] * (1 - u) + past[:, low + 1] * u
        fine[:, -1] = past[:, -1]
        seen, out = np.isfinite(fine).all(-1), np.full((len(past), 12, 2), np.nan, np.float32)
        h = np.nan_to_num(fine - past[:, -1].mean(0)).astype(np.float32)
        with torch.no_grad():
            path = net(torch.from_numpy(h.transpose(1, 0, 2)[None].copy()), torch.from_numpy(seen.T[None].astype(np.float32)), 5)[0, ..., :2].cumsum(0).numpy()
        for axis in (0, 1):
            for i in range(len(past)):
                out[i, :3, axis] = np.interp(T[:3], np.arange(6) * .25, np.r_[0, path[:, i, axis]])
        return out
    return run


def turning(past, future):
    """45 degrees or more between the walk now and 2.4 to 4.8 s later, both at 0.3 m/s or more."""
    a, b = past[:, -1] - past[:, -2], (future[:, 11] - future[:, 5]) / 6
    na, nb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
    cosine = (a * b).sum(1) / np.maximum(na * nb, 1e-9)
    return (np.minimum(na, nb) >= .12) & (cosine <= np.cos(np.radians(45)))


def errors(run, recordings, stride=None):
    """Per person and window: recording, complete, steps seen, turning, distance at each step."""
    rows = []
    for i, r in enumerate(recordings):
        for past, future in standard.scenes(r, stride or r.every):
            full, part = standard.kinds(past, future)
            if r.dataset == "eth_ucy" and full.sum() < 2:
                full[:] = False  # as in the papers: at least two complete tracks in a window
            keep = full | part
            if keep.any():
                e = np.linalg.norm(run(past) - (future - past[:, -1:]), axis=-1)[keep]
                rows.append(np.c_[np.full(keep.sum(), i), full[keep], np.isfinite(past[keep]).all(-1).sum(1), turning(past, future)[keep], e])
    return np.concatenate(rows)


def job(task):
    torch.set_num_threads(1)
    folder, scene, name, build, args = task
    recordings = [r for r in standard.load(folder / "standard.npz") if r.name != "eth_real_time" and
                  (r.dataset, r.split) == (("sdd", "test") if scene == "sdd" else ("eth_ucy", f"{scene}/test"))]
    return scene, name, errors(globals()[build](*args) if args else globals()[build], recordings)


# GST (D) in Table I of the paper: AOE and FOE in metres, mean over seeds
TABLE_I = {"eth": (.96, 2.09), "hotel": (.21, .38), "univ": (.50, 1.08), "zara1": (.40, .86), "zara2": (.32, .70)}


def paper(folder):
    """Runs of train_gst.py paper:SCENE on the windows that the authors keep for the test."""
    everything = standard.load(folder / "standard.npz")
    with open(folder / "paper.csv", "w", newline="") as handle:
        out = csv.writer(handle)
        out.writerow(["scene", "model", "tracks", "AOE", "FOE"])
        for scene in standard.SCENES:
            models = {"constant velocity": straight, **{p.stem.split("_", 2)[2].replace("_", " seed "): gst(p) for p in sorted((folder / "runs").glob(f"paper_{scene}_*.pt"))}}
            errors_ = {m: [] for m in models}
            for r in everything:
                if r.dataset == "eth_ucy" and r.split == f"{scene}/test" and r.name != "eth_real_time":
                    windows = list(standard.scenes(r))
                    for past, future in windows[int(.8 * len(windows)):]:
                        full, _ = standard.kinds(past, future)
                        for m, run in models.items() if full.any() else ():
                            errors_[m].append(np.linalg.norm(run(past) - (future - past[:, -1:]), axis=-1)[full])
            print(f"{scene:7s}paper {TABLE_I[scene][0]:.2f}/{TABLE_I[scene][1]:.2f}", end="")
            for m, e in errors_.items():
                e = np.concatenate(e)
                out.writerow([scene, m, len(e), round(float(e.mean()), 4), round(float(e[:, -1].mean()), 4)])
                print(f"   {m} {e.mean():.2f}/{e[:, -1].mean():.2f}", end="")
            print(f"   ({len(e)} tracks)")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path)
    parser.add_argument("implicit", type=Path, nargs="?")
    parser.add_argument("stgcnn", type=Path, nargs="?")
    parser.add_argument("crowdnav", type=Path, nargs="?")
    parser.add_argument("--paper", action="store_true")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    if args.paper:
        return paper(args.folder)
    if not args.crowdnav:
        parser.error("needs the three checkouts")
    tasks = []
    for scene in (*standard.SCENES, "sdd"):
        tasks += [(args.folder, scene, "constant velocity", "straight", ()), (args.folder, scene, "Social-Implicit", "implicit", (args.implicit, scene)),
                  (args.folder, scene, "GST CrowdNav", "crowdnav", (args.crowdnav,))]
        if scene != "sdd":  # the authors of Social-STGCNN give no weights for SDD
            tasks.insert(-2, (args.folder, scene, "Social-STGCNN", "stgcnn", (args.stgcnn, scene)))
        tasks += [(args.folder, scene, f"GST {p.stem.split('_', 1)[1].replace('_', ' seed ')}", "gst", (p,)) for p in sorted((args.folder / "runs").glob(f"{scene}_*.pt"))]
    with ProcessPoolExecutor(args.workers) as pool:
        found = {(scene, name): rows for scene, name, rows in pool.map(job, tasks)}
    names = list(dict.fromkeys(name for _, name in found))
    with open(args.folder / "scores.csv", "w", newline="") as handle:
        out = csv.writer(handle)
        out.writerow(["scene", "model", "group", "tracks", "ADE", "FDE", *(f"error@{t:.1f}" for t in T)])
        for (scene, name), rows in found.items():
            for group, pick in (("complete", rows[:, 1] == 1), ("partly", rows[:, 1] == 0), ("seen 2 or 3 steps", rows[:, 2] <= 3), ("turning", (rows[:, 1] == 1) & (rows[:, 3] == 1))):
                e = rows[pick, 4:]
                out.writerow([scene, name, group, len(e), *(np.round([e.mean(), e[:, -1].mean(), *e.mean(0)], 4))])
    for group, pick in (("complete", 1), ("partly", 0)):
        print(f"\n{group}: ADE/FDE in metres\n{'':26s}" + "".join(f"{s:>13s}" for s in (*standard.SCENES, "mean", "sdd")))
        for name in names:
            values = [(lambda e: (e.mean(), e[:, -1].mean()))(found[s, name][found[s, name][:, 1] == pick, 4:]) for s in standard.SCENES if (s, name) in found]
            if len(values) == 5:
                rows = found.get(("sdd", name))
                more = [(lambda e: (e.mean(), e[:, -1].mean()))(rows[rows[:, 1] == pick, 4:])] if rows is not None else []
                print(f"{name:26s}" + "".join(f"{a:7.2f}/{b:.2f} " for a, b in (*values, np.mean(values, 0), *more)))


if __name__ == "__main__":
    main()
