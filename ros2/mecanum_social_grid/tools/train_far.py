"""Train the far network of social_profile:=near_far. Offline only, needs PyTorch, onnx and onnxruntime.

    git clone https://github.com/abduallahmohamed/Social-STGCNN.git   # commit 333d3a5
    python tools/ablation/thor_magni.py download
    python tools/train_far.py data  FOLDER                 THÖR-MAGNI train days as 10 Hz tracks
    python tools/train_far.py train FOLDER Social-STGCNN --seed 1 --minutes 4
    python tools/train_far.py fit   FOLDER Social-STGCNN   blend and uncertainty for Blend in stgcnn_core.py, and far.onnx

Social-STGCNN with the authors' layers: 8 positions and 12 predictions 0.4 s apart. It predicts the change from walking
straight on. Trained on 26 sessions of the train days and the ETH/UCY scenes hotel, univ, zara1 and zara2. Six sessions
(HOLD) choose the epoch and fit the blend, the scene eth shows what happens in a place it never saw. The validation and
test days are not read here. Tracks get the position noise measured behind this robot's fusion, histories that began
recently, missing people, any direction, and 0.6 to 1.8 times the speed.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG / "scripts"), str(PKG / "tools/ablation")]
HOLD = ("120522_SC1B_R2", "120522_SC3A_R1", "130522_SC2_R2", "130522_SC3B_R1", "300922_SC4A_R4", "300922_SC5_R2")
# Up to this distance in metres: standard deviation along and across the line of sight.
NOISE = np.array([[1.5, .078, .053], [2.5, .074, .051], [3.5, .078, .054], [5, .113, .070], [7, .166, .093], [99, .176, .166]])
CHI80 = -2 * np.log(.2)
T = np.arange(1, 13) * .4


# Data

def session(path):
    import thor_magni

    return path.stem.replace("THOR-Magni_", ""), np.stack(list(thor_magni.read(path).values()))[:, ::10].astype(np.float32)


def data(folder):
    import thor_magni

    files = [f for day in thor_magni.DAYS["train"] for f in sorted((thor_magni.DATA / "csv").glob(f"*_{day}_*.csv"))]
    folder.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(3) as pool:
        np.savez_compressed(folder / "train.npz", **dict(pool.map(session, files)))
    print(len(files), "sessions")


def thor(folder, hold, stride):
    """Scenes: (session, N x 29 x 2 past at 10 Hz, N x 12 x 2 future), NaN where nobody knows."""
    out = []
    for name, x in np.load(folder / "train.npz").items():
        if (name in HOLD) != hold:
            continue
        for k in range(8, x.shape[1] - 4, stride):
            past, future = np.full((len(x), 29, 2), np.nan, np.float32), np.full((len(x), 12, 2), np.nan, np.float32)
            start, ahead = max(0, k - 28), k + 4 * np.arange(1, 13)
            past[:, 29 - (k - start + 1):] = x[:, start:k + 1]
            inside = ahead < x.shape[1]
            future[:, inside] = x[:, ahead[inside]]
            use = np.isfinite(past[:, -8:]).all((1, 2))
            if use.any() and np.isfinite(future[use]).any():
                out.append((name, past[use], future[use]))
    return out


def ucy(checkout, names, stride=1):
    out = []
    for name in names:
        for path in sorted((checkout / "datasets" / name / "test").glob("*.txt")):
            rows = np.loadtxt(path)
            at = [{int(r[1]): r[2:4] for r in rows[rows[:, 0] == t]} for t in np.unique(rows[:, 0])]
            for i in range(0, len(at) - 19, stride):
                ids = [p for p in at[i + 7] if p in at[i + 6] and p in at[i + 5]]
                if not ids:
                    continue
                w = np.array([[at[j].get(p, (np.nan, np.nan)) for j in range(i, i + 20)] for p in ids], np.float32)
                past = np.full((len(ids), 29, 2), np.nan, np.float32)
                for a in range(7):
                    for b in range(5):
                        past[:, 4 * a + b] = w[:, a] * (1 - b / 4) + w[:, a + 1] * b / 4
                if np.isfinite(w[:, 8:]).any():
                    out.append((name, past, w[:, 8:]))
    return out


def observed(past, rng, noise):
    """The past as the tracker has it, extended backwards like tracking.extended(). noise: "train", "robot" or None."""
    n, h = len(past), past.copy()
    if noise:
        scale = 1. if noise == "robot" else 0. if rng.random() < .2 else rng.uniform(0, 1.3)
        std = NOISE[np.searchsorted(NOISE[:, 0], rng.uniform(1, 7.5, n)).clip(0, 5), 1:] * scale
        e = rng.standard_normal((n, 29, 2))
        for k in range(1, 29):
            e[:, k] = .8 * e[:, k - 1] + .6 * e[:, k]
        e, angle = e * std[:, None], rng.uniform(-np.pi, np.pi, n)
        c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
        h += np.stack([e[..., 0] * c - e[..., 1] * s, e[..., 0] * s + e[..., 1] * c], -1).astype(np.float32)
        for i in range(n):
            if rng.random() < .5:
                h[i, :rng.integers(0, 22)] = np.nan
    known = np.isfinite(h).all(-1)
    first = 29 - np.argmin(np.c_[known[:, ::-1], np.zeros(n, bool)], 1)  # start of the unbroken end
    k, one = np.arange(29), np.arange(n)
    velocity = (h[:, -1] - h[one, first]) / np.maximum(28 - first, 1)[:, None]
    line = h[one, first][:, None] + velocity[:, None] * (k - first[:, None])[..., None]
    return np.where((k >= first[:, None])[..., None], h, line).astype(np.float32)


# Network

def network(checkout):
    import torch
    import torch.nn as nn

    spec = importlib.util.spec_from_file_location("upstream", checkout / "model.py")
    upstream = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(upstream)

    class Far(nn.Module):
        """The authors' network for a batch of scenes with their own graphs, plus the mean step of the last 0.8 s."""

        def __init__(self):
            super().__init__()
            self.net = upstream.social_stgcnn(n_stgcnn=1, n_txpcnn=5, input_feat=2, output_feat=5, seq_len=8, pred_seq_len=12, kernel_size=3)
            nn.init.zeros_(self.net.tpcnn_ouput.weight)
            nn.init.zeros_(self.net.tpcnn_ouput.bias)

        def forward(self, v, a):
            g, net = self.net.st_gcns[0], self.net
            x = torch.einsum("nctv,ntvw->nctw" if a.dim() == 4 else "nctv,tvw->nctw", g.gcn.conv(v), a)
            x = g.prelu(g.tcn(x) + g.residual(v))
            x = x.reshape(x.shape[0], 8, 5, x.shape[3])
            x = net.prelus[0](net.tpcnns[0](x))
            for k in range(1, 4):
                x = net.prelus[k](net.tpcnns[k](x)) + x
            x = net.tpcnn_ouput(x)
            x = x.reshape(x.shape[0], 5, 12, x.shape[3])
            return torch.cat([x[:, :2] + v[:, :, -2:].mean(2, keepdim=True), x[:, 2:]], 1)
    return Far()


def laplacian(v):
    """graph() of stgcnn_core for a batch: B x 2 x 8 x N to B x 8 x N x N."""
    import torch

    x = v.permute(0, 2, 3, 1)
    d, eye = torch.cdist(x, x), torch.eye(x.shape[2])
    a = torch.where(d > 1e-7, 1 / d.clamp_min(1e-7), torch.zeros_like(d)) * (1 - eye) + eye
    root = a.sum(-1).rsqrt()
    return eye - root[..., :, None] * a * root[..., None, :]


def cumulative(out):
    """Mean displacement and covariance (xx, xy, yy), B x N x 12, with independent steps."""
    import torch

    s = out[:, 2:4].clamp(-8, 3).exp().permute(0, 3, 2, 1)
    r = torch.tanh(out[:, 4]).permute(0, 2, 1).clamp(-.95, .95)
    return (out[:, :2].permute(0, 3, 2, 1).cumsum(2), (s[..., 0]**2).cumsum(2),
            (r * s[..., 0] * s[..., 1]).cumsum(2), (s[..., 1]**2).cumsum(2))


def loss_of(out, y):
    """Distance after 1.2 s, where this network is used, then the whole path and the likelihood of the positions."""
    import torch

    ok, y = torch.isfinite(y).all(-1), torch.nan_to_num(y)
    mean, a, b, c = cumulative(out)
    e = mean - y

    def length(q, use):
        return (torch.sqrt((q**2).sum(-1) + 1e-4) * use).sum() / use.sum().clamp_min(1)
    a, c = a + .0025, c + .0025
    det = a * c - b * b
    nll = .5 * (c * e[..., 0]**2 - 2 * b * e[..., 0] * e[..., 1] + a * e[..., 1]**2) / det + .5 * torch.log(det)
    return (length(e[:, :, 3:] - e[:, :, 2:3], ok[:, :, 3:] & ok[:, :, 2:3]) + .3 * length(e, ok)
            + .1 * (nll.clamp_max(50) * ok).sum() / ok.sum().clamp_min(1))


def batches(scenes, rng, noise, size=64):
    """Scenes with the same number of people together, so nobody is padded. Training drops people and turns the scene."""
    import torch

    waiting, train = {}, noise == "train"

    def tensors(rows):
        h, y = (np.stack(z) for z in zip(*rows))
        if train:
            n, angle = len(h), rng.uniform(-np.pi, np.pi, len(h))
            c, s = np.cos(angle), np.sin(angle)
            m = np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], 1)
            m[rng.random(n) < .5, :, 1] *= -1
            m *= np.where(rng.random(n) < .5, np.exp(rng.uniform(np.log(.6), np.log(1.8), n)), 1.)[:, None, None]
            h, y = (np.einsum("bnti,bij->bntj", z, m.astype(np.float32)) for z in (h, y))
        v = torch.from_numpy(np.ascontiguousarray(np.diff(h, axis=2, prepend=h[:, :, :1]).transpose(0, 3, 2, 1)))
        return v, laplacian(v), torch.from_numpy(np.ascontiguousarray(y))
    for i in rng.permutation(len(scenes)) if train else range(len(scenes)):
        _, past, future = scenes[i]
        keep = np.arange(len(past))
        if train:
            keep = rng.permutation(keep)[:max(1, round(len(keep) * rng.uniform(.3, 1)))]
        keep = keep[:12]
        if not np.isfinite(future[keep]).any():
            continue
        h = observed(past[keep], rng, noise)[:, ::4]
        rows = waiting.setdefault(len(keep), [])
        rows.append((h - h.mean((0, 1)), future[keep] - past[keep][:, -1:]))
        if len(rows) == size:
            yield tensors(waiting.pop(len(keep)))
    for rows in waiting.values():
        yield tensors(rows)


def error(net, scenes):
    """Mean distance in cm at 2.4, 3.6 and 4.8 s, counted from the position at 1.2 s."""
    import torch

    rows = []
    net.eval()
    with torch.no_grad():
        for v, a, y in batches(scenes, np.random.default_rng(0), "robot"):
            e = cumulative(net(v, a))[0] - y
            rows.append(torch.linalg.norm(e[:, :, [5, 8, 11]] - e[:, :, 2:3], dim=-1).reshape(-1, 3).numpy())
    return 100 * np.nanmean(np.concatenate(rows), 0)


def train(folder, checkout, seed, minutes):
    import torch

    torch.set_num_threads(2)
    torch.manual_seed(seed)
    rng, net = np.random.default_rng(seed), network(checkout)
    scenes = thor(folder, False, 3) + ucy(checkout, ("hotel", "univ", "zara1", "zara2"))
    hold, other = thor(folder, True, 20), ucy(checkout, ("eth",), 3)
    optimizer = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-4)
    start, best, done, checks = time.monotonic(), np.inf, 0., 0
    while done < 1:
        for v, a, y in batches(scenes, rng, "train"):
            done = (time.monotonic() - start) / (60 * minutes)
            for group in optimizer.param_groups:
                group["lr"] = 2e-3 * (.02 + .49 * (1 + np.cos(np.pi * min(1., done))))
            net.train()
            optimizer.zero_grad()
            loss_of(net(v, a), y).backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.)
            optimizer.step()
            if done * 10 >= checks + 1 or done >= 1:
                checks += 1
                now = error(net, hold)
                print(f"{100 * done:3.0f} %  held-out sessions {now.round(1)}  unseen place {error(net, other).round(1)} cm", flush=True)
                if now.mean() < best:
                    best = now.mean()
                    torch.save(net.state_dict(), folder / "far.pt")
            if done >= 1:
                break


# Blend and uncertainty

def collect(net, scenes, near, noise, limit=1500):
    """Both networks on the same noisy past, as DualPredictor sees it."""
    import torch
    from tracking import recent_motion

    rng, rows = np.random.default_rng(0), []
    net.eval()
    for i in rng.permutation(len(scenes))[:limit]:
        name, past, future = scenes[i]
        pick = rng.permutation(len(past))[:max(1, round(len(past) * rng.uniform(.3, 1)))][:12]
        h = observed(past[pick], rng, noise)
        fine = h[:, -8:]
        a, ca = near.distribution(fine)
        v = torch.from_numpy(np.ascontiguousarray(np.diff(h[:, ::4], axis=1, prepend=h[:, :1]).transpose(2, 1, 0)[None]))
        with torch.no_grad():
            b, xx, xy, yy = (z[0].numpy().astype(float) for z in cumulative(net(v, laplacian(v))))
        cb = np.stack([xx, xy, xy, yy], -1).reshape(-1, 12, 2, 2)
        for k in range(len(h)):
            velocity, turning = recent_motion(fine[k])
            rows.append((name, future[pick[k]] - h[k, -1], a[k], ca[k], b[k], cb[k], velocity, turning,
                         np.linalg.norm(np.ptp(fine[k], axis=0)) < .08))
    return {k: np.array(v) for k, v in zip(("name", "y", "a", "ca", "b", "cb", "v", "turning", "held"), zip(*rows))}


def weights(d, turning):
    """Share of the far network against the straight line that brings each position after 1.2 s closest, least squares."""
    q = (np.linalg.norm(d["v"], axis=1) > .3) & (d["turning"] == turning) & ~d["held"]
    line, y, near = d["v"][q, None] * T[:, None], d["y"][q], d["a"][q, -1]
    x, w = d["b"][q] - line, np.zeros(12)

    def solve(k, third):
        ok = np.isfinite(y[:, k]).all(1)
        left = (x[:, k] - (x[:, 2] if third is None else 0.))[ok]
        right = (y[:, k] - near - line[:, k] + line[:, 2] + (0. if third is None else third * x[:, 2]))[ok]
        return float(np.clip((left * right).sum() / (left * left).sum(), 0, 1))
    w[:3] = solve(3, None)
    for k in range(3, 12):
        w[k] = solve(k, w[2])
    return w


def quantile(squared):
    return np.array([np.quantile(column[np.isfinite(column)], .8) for column in squared.T]) / CHI80


def fit(folder, checkout):
    import onnx
    import onnxruntime as ort
    import stgcnn_core as core
    import torch

    torch.set_num_threads(2)
    net = network(checkout)
    net.load_state_dict(torch.load(folder / "far.pt", weights_only=True))
    near, scenes = core.Predictor(PKG / "model" / core.FULL52.filename, "cpu"), thor(folder, True, 7)

    def forecast(d, blend):
        path, cov = core.combine(d["a"], d["ca"], d["b"], d["cb"], d["v"], d["turning"], blend)
        e = d["y"] - path[:, 4::4]
        return e, np.einsum("nki,nkij,nkj->nk", e, np.linalg.inv(cov[:, 4::4]), e)

    clean = collect(net, scenes, near, None)
    still = np.maximum.accumulate(np.sqrt(quantile((clean["y"][clean["held"]]**2).sum(-1))))

    def fitted(d):
        ones = np.ones(12)
        blend = core.Blend(weights(d, False), weights(d, True), ones, still)
        moving = (np.linalg.norm(d["v"], axis=1) > .12) & ~d["held"]
        return core.Blend(blend.straight, blend.turning, quantile(forecast(d, blend)[1][moving]), still)

    def show(label, d, blend):
        e, m = forecast(d, blend)
        k, moving = [2, 5, 8, 11], ~d["held"] & (np.linalg.norm(d["v"], axis=1) > .3)
        held = np.where(np.isfinite(m), m < CHI80, np.nan)[moving][:, k]
        print(f"{label:28s} cm at 1.2 2.4 3.6 4.8 s {(100 * np.nanmean(np.linalg.norm(e, axis=-1)[:, k], 0)).round(1)}  "
              f"inside the 80 % ellipse {np.nanmean(held, 0).round(2)}")
    d = collect(net, scenes, near, "robot")
    first = np.isin(d["name"], HOLD[::2])
    halves = [{k: v[q] for k, v in d.items()} for q in (first, ~first)]
    for i in (0, 1):  # each half with what the other half gave
        show(f"held-out sessions, half {i + 1}", halves[i], fitted(halves[1 - i]))
    blend = fitted(d)
    show("unseen place (eth)", collect(net, ucy(checkout, ("eth",), 2), near, "robot"), blend)
    print(json.dumps({k: np.round(getattr(blend, k), 2).tolist() for k in ("straight", "turning", "variance", "still")}))

    torch.set_num_threads(1)
    path = folder / "far.onnx"
    with torch.no_grad():
        torch.onnx.export(net.eval(), (torch.zeros(1, 2, 8, 2), torch.zeros(8, 2, 2)), str(path), input_names=["v", "a"],
                          output_names=["params"], opset_version=17, dynamo=False,
                          dynamic_axes={"v": {3: "people"}, "a": {1: "people", 2: "people"}, "params": {3: "people"}})
        onnx.checker.check_model(str(path))
        run, rng = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"]), np.random.default_rng(42)
        for n in range(1, 13):
            v = torch.from_numpy(rng.normal(0, .3, (1, 2, 8, n)).astype("f"))
            a = laplacian(v)[0]
            np.testing.assert_allclose(run.run(["params"], {"v": v.numpy(), "a": a.numpy()})[0], net(v, a).numpy(), atol=2e-5)
    print("PyTorch/ONNX parity N=1..12 OK", hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["data", "train", "fit"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("checkout", type=Path, nargs="?")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--minutes", type=float, default=4.)
    args = parser.parse_args()
    if args.command == "data":
        data(args.folder)
    elif args.checkout is None:
        parser.error("needs the Social-STGCNN checkout")
    elif args.command == "train":
        train(args.folder, args.checkout, args.seed, args.minutes)
    else:
        fit(args.folder, args.checkout)
