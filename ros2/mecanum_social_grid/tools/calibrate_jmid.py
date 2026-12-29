"""Calibrate the scenarios of social_profile:=jmid. The network keeps its 420,106 weights. Offline only, needs PyTorch.

    calibrate_jmid.py collect OUT.npz FORECAST.pkl... --prepared FOLDER    forecasts of tools/ablation/replay.py beside the truth
    calibrate_jmid.py fit     HELD.npz                                     six sessions of the train days the network never saw
    calibrate_jmid.py score   DATA.npz                                     before and after, with the values of jmid_risk

What is fitted is the softness the planner puts around each of the 20 scenarios: scenario_error + scenario_error_growth * t,
with the log score of the true position under the 20 softened scenarios. That is a proper score: neither too wide nor too
narrow a set can win. Quality is checked with other measures: how often the truth lies in the region that should hold 10, 20
... 90 % (coverage), the energy score, and how true the chance of meeting somebody is (Brier score, reliability).
Stretching the scenarios themselves, along or across the way, by time or by walking speed, was tried as well and gained
nothing on left-out sessions: the network draws them wide enough, only the space between them was missing.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import pickle
import sys

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG / "scripts"), str(PKG / "tools/ablation"), str(PKG.parent / "dynamuhsim_navigation")]
HOLD = ("120522_SC1B_R2", "120522_SC3A_R1", "130522_SC2_R2", "130522_SC3B_R1", "300922_SC4A_R4", "300922_SC5_R2")  # train_far.py
T = np.arange(1, 13) * .4
LEVELS = np.arange(1, 10) / 10
RADIUS, CRUISE = .65, .48


def collect(out, files, prepared):
    import metrics as m

    rows = {k: [] for k in ("paths", "truth", "v", "session", "frame", "robot")}
    frame = 0
    for file in files:
        with open(file, "rb") as handle:
            runs = pickle.load(handle)["runs"]
        for name, run in runs.items():
            with open(prepared / f"{name.split('|')[0]}" / "head.pkl", "rb") as handle:
                head = pickle.load(handle)
            people = [m.Reference(*r) for r in head["reference"].values()]
            session = str(head["cluster"]).replace("THOR-Magni_", "")
            base = np.array([r[1:3] for r in head["base"]], float)
            last = 0
            for f in run["frames"]:
                sent = [s for s in f["sent"] if s[5] is not None and len(s[5]) > 3]
                if not sent or f["stamp"] - last < 190_000_000:
                    continue
                last, frame = f["stamp"], frame + 1
                now = np.array([r.at(f["stamp"])[0] for r in people])
                for i, j in m.pair(np.array([s[5][3][0, 0] for s in sent]), now).items():
                    truth = people[i].at(f["stamp"] + (T * 1e9).astype(np.int64))
                    if np.isfinite(truth[:3]).all():
                        rows["paths"].append(sent[j][5][3])
                        rows["truth"].append(truth)
                        rows["v"].append(sent[j][2:4])
                        rows["session"].append(session)
                        rows["frame"].append(frame)
                        rows["robot"].append(base[0])
    np.savez_compressed(out, **{k: np.array(v) for k, v in rows.items()})
    names, count = np.unique(rows["session"], return_counts=True)
    print(out, len(rows["frame"]), "windows,", frame, "frames,", dict(zip(names.tolist(), count.tolist())))


def load(path, sessions=None):
    d = dict(np.load(path))
    keep = np.isin(d["session"], sessions) if sessions is not None else np.ones(len(d["frame"]), bool)
    return {k: v[keep] for k, v in d.items()}


BEFORE = {"scenario_error": .05, "scenario_error_growth": .06}  # of jmid


def softness(c, t):
    """Standard deviation around one scenario at the times t."""
    return c["scenario_error"] + c["scenario_error_growth"] * t


def fit(d, steps=250):
    import torch

    away = torch.from_numpy(d["paths"][:, :, 1:] - np.nan_to_num(d["truth"])[:, None]).float()
    known = torch.from_numpy(np.isfinite(d["truth"]).all(-1))
    squared, t = (away**2).sum(-1), torch.from_numpy(T).float()
    # Sessions count the same, whatever their length.
    _, which, count = np.unique(d["session"], return_inverse=True, return_counts=True)
    weight = torch.from_numpy(1 / count[which]).float()[:, None] * known
    soft = torch.tensor([.05, .06]).log().requires_grad_()
    optimizer = torch.optim.Adam([soft], .03)
    for _ in range(steps):
        s = soft[0].exp() + soft[1].exp() * t
        logp = torch.logsumexp(-squared / (2 * s**2), 1) - np.log(squared.shape[1]) - 2 * torch.log(s) - np.log(2 * np.pi)
        logp = torch.logaddexp(logp, torch.tensor(-7.))  # someone 5 m from every scenario must not decide everything
        loss = -(logp * weight).sum() / weight.sum()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    return dict(zip(BEFORE, np.round(soft.exp().tolist(), 3).tolist()))


def chances(paths, walk, soft):
    """Chance of the planner to come within RADIUS of anybody: paths S x N x 13 x 2, walk 36 x 2."""
    from scipy.special import ndtr

    at = np.arange(36) * .25
    i = np.minimum(at.astype(int), 11)
    fine = paths[..., i, :] + (paths[..., i + 1, :] - paths[..., i, :]) * (at - i)[:, None]
    z = (RADIUS - np.linalg.norm(fine - walk, axis=-1)) / soft
    return 1 - np.prod(1 - ndtr(z.max(-1)), axis=-1).mean(), fine


def measures(d, c, seed=0):
    rng, soft, p = np.random.default_rng(seed), softness(c, T), d["paths"]
    q, known = p[:, :, 1:], np.isfinite(d["truth"]).all(-1)
    truth = np.nan_to_num(d["truth"])

    def density(x):  # x: N x M x 12 x 2 under the mixture
        e = ((x[:, :, None] - q[:, None])**2).sum(-1) / (2 * soft**2)
        return np.exp(-e).mean(2) / (2 * np.pi * soft**2)
    drawn = np.take_along_axis(q, rng.integers(0, q.shape[1], (len(q), 60))[..., None, None], 1) + rng.normal(size=(len(q), 60, 12, 2)) * soft[:, None]
    here = density(truth[:, None])
    level = (density(drawn) > here).mean(1)  # the region up to the truth holds this share
    cover = np.array([[(level[known[:, k], k] <= a).mean() for a in LEVELS] for k in range(12)])
    gap = lambda a, b: np.sqrt(((a - b)**2).sum(-1))
    energy = gap(drawn, truth[:, None]).mean(1) - .5 * gap(drawn[:, :30], drawn[:, 30:]).mean(1)
    out = {"cm": 100 * np.array([gap(q.mean(1), truth)[known[:, k], k].mean() for k in (0, 2, 5, 8, 11)]),
           "log": np.log(np.maximum(here[:, 0], 1e-3))[known].mean(), "energy_cm": 100 * energy[known].mean(),
           "cover80": 100 * cover[[0, 2, 5, 8, 11], 7], "miscoverage": 100 * np.abs(cover - LEVELS).mean()}
    chance, met = [], []
    order = np.argsort(d["frame"], kind="stable")
    groups = np.split(order, np.flatnonzero(np.diff(d["frame"][order])) + 1)
    soft36 = softness(c, np.arange(36) * .1)
    for g in groups:
        g = g[known[g, :9].all(1)]
        if not len(g):
            continue
        real = np.concatenate([d["paths"][g, 0, :1], truth[g]], 1)
        for _ in range(6):  # a robot at cruise speed somewhere near one of them
            a, b = rng.uniform(-np.pi, np.pi, 2)
            walk = real[rng.integers(len(g)), 0] + rng.uniform(.9, 4) * np.array([np.cos(a), np.sin(a)])
            walk = walk + CRUISE * .1 * np.arange(36)[:, None] * np.array([np.cos(b), np.sin(b)])
            _, fine = chances(real[None], walk, soft36)
            distance = np.linalg.norm(fine[0] - walk, axis=-1)
            if distance[:, 0].min() > .8:
                chance.append(chances(p[g].transpose(1, 0, 2, 3), walk, soft36)[0])
                met.append(distance.min() < RADIUS)
    chance, met = np.array(chance), np.array(met, float)
    bins = np.clip((chance * 10).astype(int), 0, 9)
    out |= {"brier": ((chance - met)**2).mean(), "bias": 100 * (chance.mean() - met.mean()),
            "reliability": 100 * sum(abs(chance[bins == b].mean() - met[bins == b].mean()) * (bins == b).mean() for b in np.unique(bins)),
            "walks": len(met)}
    return out


def show(name, x):
    print(f"{name:28s} cm {np.round(x['cm']).astype(int)} | log {x['log']:6.3f} energy {x['energy_cm']:5.1f} cm | 80 % region holds "
          f"{np.round(x['cover80']).astype(int)} %, off by {x['miscoverage']:4.1f} | meeting: Brier {x['brier']:.4f} bias {x['bias']:+.1f} "
          f"off by {x['reliability']:.1f} % ({x['walks']})", flush=True)


def left_out(job):
    """One session with the values of the other five."""
    import torch

    torch.set_num_threads(1)
    path, session = job
    d = load(path, [session])
    return measures(d, BEFORE), measures(d, fit(load(path, [s for s in HOLD if s != session])))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["collect", "fit", "score"])
    parser.add_argument("file", type=Path)
    parser.add_argument("forecasts", type=Path, nargs="*")
    parser.add_argument("--prepared", type=Path)
    args = parser.parse_args()
    if args.command == "collect":
        collect(args.file, args.forecasts, args.prepared)
    elif args.command == "fit":
        with ProcessPoolExecutor(3) as pool:
            pairs = list(pool.map(left_out, [(args.file, s) for s in HOLD]))
        for name, left in zip(("as trained, left-out sessions", "calibrated, left-out sessions"), zip(*pairs)):
            show(name, {k: np.mean([x[k] for x in left], 0) if k != "walks" else sum(x[k] for x in left) for k in left[0]})
        print("fitted on all six:", fit(load(args.file, HOLD)))
    else:
        from dynamuhsim_control.social import JMID_RISK

        d = load(args.file)
        show("as trained", measures(d, BEFORE))
        show("calibrated", measures(d, {k: JMID_RISK[k] for k in BEFORE}))
