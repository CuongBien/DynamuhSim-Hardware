"""Fit and export a network of train_gst.py robot. Offline only, needs PyTorch, onnx and onnxruntime.

    python fit_gst.py FOLDER [RUN.pt ...]     scores the runs on the six held-out THÖR-MAGNI sessions (HOLD of train_far.py),
                                              prints WEIGHT and VARIANCE for scripts/gst_core.py, writes FOLDER/gst.onnx

The held-out people get the position noise of this robot's fusion at 10 Hz. Half of the time they appeared only 0.4 to
1.2 s ago. The validation and test days are not read here.
"""

import argparse
import hashlib
from pathlib import Path
import sys

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[1] / "scripts")]
import gst_core
from gst_net import Gst
import standard
from stgcnn_core import FULL52, Predictor
from tracking import extended, recent_motion
from train_far import CHI80, HOLD, NOISE, weights
from train_gst import neighbourhoods

KNOTS = np.arange(1, 13) * .4


def network(path):
    saved = torch.load(path, map_location="cpu", weights_only=False)  # written by train_gst.py
    net = Gst(sparse=saved["sparse"])
    net.load_state_dict(saved["weights"])
    return net.eval()


def people(recordings, stride=11, seed=0):
    """Tracks as the robot has them: 29 positions every 0.1 s with noise, when the person appeared, and the true future."""
    rng, out = np.random.default_rng(seed), []
    for r in recordings:
        for k in range(28, r.xy.shape[1] - 48, stride):
            past, future = r.xy[:, k - 28:k + 1], r.xy[:, k + 4:k + 49:4]
            use = np.isfinite(past[:, -5:]).all((1, 2)) & np.isfinite(future).all((1, 2))
            for g in neighbourhoods(r.xy[use, k]) if use.any() else ():
                h, y = past[use][g].astype(float), future[use][g]
                std = NOISE[np.searchsorted(NOISE[:, 0], rng.uniform(1, 7.5, len(h))).clip(0, 5), 1:]
                e = rng.standard_normal((len(h), 29, 2))
                for j in range(1, 29):
                    e[:, j] = .8 * e[:, j - 1] + .6 * e[:, j]
                angle = rng.uniform(-np.pi, np.pi, len(h))
                c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
                e *= std[:, None]
                h += np.stack([e[..., 0] * c - e[..., 1] * s, e[..., 0] * s + e[..., 1] * c], -1)
                first = np.where(rng.random(len(h)) < .5, rng.integers(16, 25, len(h)), 0)
                for row, f in zip(h, first):
                    row[:f] = np.nan
                    known = np.isfinite(row).all(1)
                    row[:29 - np.argmin(np.r_[known[::-1], False])] = np.nan  # the unbroken end only, as the tracker keeps it
                out.append((r.name, h, y))
    return out


def collect(net, scenes):
    """Both networks on the same noisy people as GstPredictor sees them: a near, b far, v velocity of the tracker."""
    near = Predictor(HERE.parents[1] / "model" / FULL52.filename, "cpu")
    rows = {k: [] for k in ("name", "y", "a", "ca", "b", "cb", "v", "seen", "held")}
    scenes = sorted(scenes, key=lambda s: len(s[1]))
    for start in range(0, len(scenes), 128):
        part = scenes[start:start + 128]
        n = max(len(h) for _, h, _ in part)
        position, flags = np.zeros((len(part), 8, n, 2), np.float32), np.zeros((len(part), 8, n), np.float32)
        for k, (_, h, _) in enumerate(part):
            history = h[:, ::4]
            flags[k, :, :len(h)] = np.isfinite(history).all(-1).T
            position[k, :, :len(h)] = np.nan_to_num(history - h[:, -1].mean(0)).transpose(1, 0, 2)
        with torch.no_grad():
            out = net(torch.from_numpy(position), torch.from_numpy(flags)).numpy()
        for k, (name, h, y) in enumerate(part):
            fine = np.stack([extended([(int(j) * 10**8, person[j]) for j in np.flatnonzero(np.isfinite(person).all(1))], 10**8) for person in h])
            far, far_cov = gst_core.decode(out[k, :, :len(h)].transpose(1, 0, 2))
            for key, value in (("name", [name] * len(h)), ("y", y - h[:, -1:]), ("b", far), ("cb", far_cov), ("seen", flags[k, :, :len(h)].T > 0),
                               ("v", [recent_motion(p)[0] for p in fine]), ("held", np.linalg.norm(np.ptp(fine, axis=1), axis=1) < .08),
                               *zip(("a", "ca"), near.distribution(fine))):
                rows[key].append(np.asarray(value))
    d = {k: np.concatenate(v) for k, v in rows.items()}
    return {**d, "turning": np.zeros(len(d["y"]), bool)}


def part_of(d, use):
    return {k: v[use] for k, v in d.items()}


def groups(d):
    brief = d["seen"].sum(1) <= gst_core.BRIEF
    return ~d["held"] & brief, ~d["held"] & ~brief


def path_of(d):
    """Error and squared distance in sigmas after each 0.4 s, with the constants now in gst_core."""
    path, cov = gst_core.join(d["a"], d["ca"], d["b"], d["cb"], d["v"], d["seen"])
    e = d["y"] - path[:, 4::4]
    return e, np.einsum("nki,nkij,nkj->nk", e, np.linalg.inv(cov[:, 4::4] + gst_core.TRACK_SIGMA**2 * np.eye(2)), e)


def fitted(d):
    """Sets the constants of gst_core and returns them."""
    gst_core.WEIGHT, gst_core.VARIANCE = np.ones((2, 12)), np.ones((2, 12))
    for g, use in enumerate(groups(d)):
        gst_core.WEIGHT[g] = weights(part_of(d, use), False)
    scale = [np.quantile(path_of(part_of(d, use))[1], .8, axis=0) / CHI80 for use in groups(d)]
    gst_core.VARIANCE = np.array(scale)
    return gst_core.WEIGHT, gst_core.VARIANCE


def export(net, path):
    import onnx
    import onnxruntime as ort

    torch.onnx.export(net, (torch.zeros(1, 8, 2, 2), torch.ones(1, 8, 2)), str(path), input_names=["position", "seen"], output_names=["params"],
                      opset_version=16, dynamo=False, dynamic_axes={"position": {2: "people"}, "seen": {2: "people"}, "params": {2: "people"}})
    onnx.checker.check_model(str(path))
    run, rng = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"]), np.random.default_rng(42)
    for n in range(1, 13):
        h, seen = rng.normal(0, .4, (1, 8, n, 2)).cumsum(1).astype("f"), (rng.random((1, 8, n)) > .3).astype("f")
        with torch.no_grad():
            expected = net(torch.from_numpy(h), torch.from_numpy(seen)).numpy()
        np.testing.assert_allclose(run.run(["params"], {"position": h, "seen": seen})[0], expected, atol=2e-4, rtol=2e-4)
    print("PyTorch/ONNX parity N=1..12 with random masks OK", hashlib.sha256(path.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path)
    parser.add_argument("runs", type=Path, nargs="*")
    args = parser.parse_args()
    torch.set_num_threads(4)
    held = [r for r in standard.load(args.folder / "standard.npz") if r.dataset == "thor_magni" and r.split == "train" and r.name in HOLD]
    scenes, best = people(held), None
    shown = [0, 1, 2, 3, 5, 8, 11]
    print("mean error in cm after", KNOTS[shown].round(1), "s, and share inside the 80 % ellipse")
    for path in args.runs or sorted((args.folder / "runs").glob("robot_*.pt")):
        net = network(path)
        d = collect(net, scenes)
        half, rows, value = np.isin(d["name"], HOLD[::2]), {0: [], 1: []}, 0.
        for one, other in ((half, ~half), (~half, half)):  # each half of the sessions is scored with what the other gave
            fitted(part_of(d, other))
            mine = part_of(d, one)
            e, squared = path_of(mine)
            for g, use in enumerate(groups(mine)):
                rows[g].append((100 * np.linalg.norm(e[use], axis=-1).mean(0), (squared[use] < CHI80).mean(0)))
        for g, label in enumerate(("seen briefly", "others")):
            error, inside = (np.mean([r[k] for r in rows[g]], 0)[shown] for k in (0, 1))
            value += error[3:].mean()
            print(f"{path.stem:18s}{label:13s}{int(groups(d)[g].sum()):6d}  {error.round(1)}  {inside.round(2)}")
        if best is None or value < best[0]:
            best = value, path, net, d
    weight, variance = fitted(best[3])
    print("best:", best[1].name)
    for name, value in (("WEIGHT", weight), ("VARIANCE", variance)):
        print(f"{name} = np.array({np.round(value, 2).tolist()})")
    export(best[2], args.folder / "gst.onnx")


if __name__ == "__main__":
    main()
