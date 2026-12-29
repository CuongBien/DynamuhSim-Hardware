"""Train GST on complete public datasets from standard.py. Offline only, needs PyTorch.

    python train_gst.py FOLDER eth --seed 1 [--sparse]     leave-one-out: every other ETH/UCY scene, as in the papers
    python train_gst.py FOLDER paper:eth                   first 80 % of one scene, the split of the GST paper
    python train_gst.py FOLDER sdd | thor                  training part of that dataset
    python train_gst.py FOLDER robot                       all of ETH/UCY in real time, SDD walkers and the THÖR-MAGNI train
                                                           days, with the position noise of this robot's fusion

FOLDER holds standard.npz. The weights with the smallest error on the validation part are kept, never by the test part.
A fixed number of steps with a fixed seed, so a run can be repeated.
"""

import argparse
from pathlib import Path
import sys
import time

import numpy as np
import torch
from torch import nn

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from gst_net import OBSERVED, PREDICTED, Gst
import standard
from train_far import HOLD, NOISE

PEOPLE = 12  # the robot forecasts at most twelve, bigger crowds are split into neighbourhoods


def neighbourhoods(xy):
    """Indices of at most twelve people each, everybody exactly once, whoever is close together."""
    left, out = np.arange(len(xy)), []
    while len(left):
        d = np.linalg.norm(xy[left] - xy[left[np.argmin(xy[left, 0])]], axis=1)
        take = left[np.argsort(d, kind="stable")[:PEOPLE]]
        out.append(take)
        left = np.setdiff1d(left, take)
    return out


def cut(recordings, stride=None):
    """All windows as neighbourhoods of (past, future)."""
    return [(past[g], future[g]) for r in recordings for past, future in standard.scenes(r, stride or r.every)
            for g in neighbourhoods(past[:, -1])]


def pick(recordings, task):
    """Training and validation windows."""
    def part(dataset, *splits, skip=()):
        return [r for r in recordings if r.dataset == dataset and r.split in splits and r.name not in skip]
    if task in standard.SCENES:
        return [cut(part("eth_ucy", f"{task}/{p}", skip=("eth_real_time",))) for p in ("train", "val")]
    if task.startswith("paper:"):
        train, val = [], []
        for r in part("eth_ucy", f"{task[6:]}/test", skip=("eth_real_time",)):
            windows = [[(past[g], future[g]) for g in neighbourhoods(past[:, -1])] for past, future in standard.scenes(r)]
            edge = int(.8 * len(windows))
            train += sum(windows[:edge], [])
            val += sum(windows[edge:], [])
        return train[:int(.9 * len(train))], train[int(.9 * len(train)):], val
    if task == "sdd":
        return cut(part("sdd", "train")), cut(part("sdd", "val"))
    days = part("thor_magni", "train")
    inner, hold = [r for r in days if r.name not in HOLD], [r for r in days if r.name in HOLD]
    if task == "thor":
        return cut(inner, 3), cut(hold)
    if task == "robot":
        # Whole scenes once. Bicycles and cars of SDD are no people to learn walking from.
        whole = [r for r in recordings if r.dataset == "eth_ucy" and r.name != "biwi_eth" and
                 (r.split in [f"{s}/test" for s in standard.SCENES] or (r.name in ("crowds_zara03", "uni_examples") and r.split in ("eth/train", "eth/val")))]
        walkers = []
        for r in part("sdd", "train", "val"):
            speed = np.linalg.norm(np.diff(r.xy, axis=1), axis=-1) / .4
            fast = np.nan_to_num(speed).max(1) > 3.
            if (~fast).any():
                walkers.append(standard.Recording(r.dataset, r.name, r.split, r.dt, r.xy[~fast], r.source))
        return cut(whole) + cut(walkers) + cut(inner, 3), cut(hold)
    raise SystemExit(f"Unknown task {task}")


def observed(past, rng, noise, short=None):
    """What the tracker has of these people: position error like behind this robot's fusion, and steps that were not seen."""
    n, h = len(past), past.copy()
    if noise in ("train", "robot"):
        scale = 1. if noise == "robot" else 0. if rng.random() < .2 else rng.uniform(0, 1.3)
        std = NOISE[np.searchsorted(NOISE[:, 0], rng.uniform(1, 7.5, n)).clip(0, 5), 1:] * scale
        e = rng.standard_normal((n, OBSERVED, 2))
        for k in range(1, OBSERVED):  # correlation 0.8 after 0.1 s
            e[:, k] = .41 * e[:, k - 1] + .912 * e[:, k]
        e, angle = e * std[:, None], rng.uniform(-np.pi, np.pi, n)
        c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
        h += np.stack([e[..., 0] * c - e[..., 1] * s, e[..., 0] * s + e[..., 1] * c], -1).astype(np.float32)
    seen = np.isfinite(h).all(-1)
    if short:
        seen[:, :OBSERVED - short] = False
    elif noise in ("train", "clean"):
        for row in seen:
            if rng.random() < .35:  # came out of a door, or into the view of the camera
                row[:rng.integers(1, OBSERVED - 1)] = False
            if rng.random() < .15:  # somebody passed in front
                k = rng.integers(1, OBSERVED - 3)
                row[k:k + rng.integers(1, 3)] = False
    return np.nan_to_num(h) * seen[..., None], seen.astype(np.float32)


def batches(windows, rng, noise=None, size=64, short=None, turn=False):
    """Tensors (B, 8, N, 2), (B, 8, N) and (B, 12, N, 2). The masks leave out whoever pads a small scene."""
    count = np.array([len(p) for p, _ in windows])
    order = rng.permutation(len(windows)) if turn else np.arange(len(windows))
    # Scenes of similar size together, within a random handful of batches, so little is padded. Every window is used.
    order = np.concatenate([part[np.argsort(count[part], kind="stable")] for part in np.array_split(order, max(1, len(order) // (16 * size)))])
    starts = np.arange(0, len(windows), size)
    for start in rng.permutation(starts) if turn else starts:
        rows = [windows[i] for i in order[start:start + size]]
        n = max(len(p) for p, _ in rows)
        h, s, y = np.zeros((len(rows), n, OBSERVED, 2), np.float32), np.zeros((len(rows), n, OBSERVED), np.float32), np.full((len(rows), n, PREDICTED, 2), np.nan, np.float32)
        for k, (past, future) in enumerate(rows):
            m = len(past)
            h[k, :m], s[k, :m] = observed(past - past[:, -1:].mean(0), rng, noise, short)
            y[k, :m] = future - past[:, -1:]
        if turn:
            angle = rng.uniform(-np.pi, np.pi, len(rows))
            c, v = np.cos(angle), np.sin(angle)
            m = np.stack([np.stack([c, -v], -1), np.stack([v, c], -1)], 1)
            m[rng.random(len(rows)) < .5, :, 1] *= -1
            m *= np.where(rng.random(len(rows)) < .5, np.exp(rng.uniform(np.log(.6), np.log(1.8), len(rows))), 1.)[:, None, None]
            h, y = (np.einsum("bnti,bij->bntj", z, m.astype(np.float32)) for z in (h, y))
        yield (torch.from_numpy(np.ascontiguousarray(h.transpose(0, 2, 1, 3))), torch.from_numpy(np.ascontiguousarray(s.transpose(0, 2, 1))),
               torch.from_numpy(np.ascontiguousarray(y.transpose(0, 2, 1, 3))))


def cumulative(out):
    """Mean displacement and covariance (xx, xy, yy) after each step, B x T x N, with independent steps."""
    s = out[..., 2:4].clamp(-6, 2).exp()
    r = torch.tanh(out[..., 4]).clamp(-.95, .95)
    return out[..., :2].cumsum(1), (s[..., 0]**2).cumsum(1), (r * s[..., 0] * s[..., 1]).cumsum(1), (s[..., 1]**2).cumsum(1)


def loss_of(out, y, near):
    """Distance over the whole horizon, for the robot once more over the first 1.6 s, and the likelihood."""
    ok, y = torch.isfinite(y).all(-1), torch.nan_to_num(y)
    mean, a, b, c = cumulative(out)
    e = mean - y

    def length(until):
        return (torch.sqrt((e[:, :until]**2).sum(-1) + 1e-4) * ok[:, :until]).sum() / ok[:, :until].sum().clamp_min(1)
    a, c = a + .0025, c + .0025
    det = a * c - b * b
    nll = .5 * (c * e[..., 0]**2 - 2 * b * e[..., 0] * e[..., 1] + a * e[..., 1]**2) / det + .5 * torch.log(det)
    return length(PREDICTED) + (length(4) if near else 0.) + .1 * (nll.clamp_max(50) * ok).sum() / ok.sum().clamp_min(1)


def error(net, windows, noise=None, short=None):
    """ADE and FDE in metres over everybody whose whole future is known."""
    ade, fde = [], []
    with torch.no_grad():
        for h, seen, y in batches(windows, np.random.default_rng(0), noise, 256, short):
            e = torch.linalg.norm(net(h, seen)[..., :2].cumsum(1) - y, dim=-1).permute(0, 2, 1).reshape(-1, PREDICTED)
            e = e[torch.isfinite(e).all(1)]
            ade.append(e.mean(1))
            fde.append(e[:, -1])
    return float(torch.cat(ade).mean()), float(torch.cat(fde).mean())


def train(folder, task, seed, steps, sparse):
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    rng, robot = np.random.default_rng(seed), task == "robot"
    windows, check, *_ = pick(standard.load(folder / "standard.npz"), task)
    if len(check) > 3000:  # evenly over all of them, only to choose the epoch
        check = check[::len(check) // 3000 + 1]
    net = Gst(sparse=sparse)
    path = folder / "runs" / f"{task.replace(':', '_')}_{'sparse' if sparse else 'full'}_{seed}.pt"
    path.parent.mkdir(exist_ok=True)
    noise = "robot" if robot else None
    print(path.stem, sum(p.numel() for p in net.parameters()), "parameters", len(windows), "windows, validation", len(check),
          "before training (constant velocity)", np.round(error(net.eval(), check, noise), 3), flush=True)
    optimizer = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-4)
    schedule = torch.optim.lr_scheduler.LambdaLR(optimizer, lambda k: .02 + .49 * (1 + np.cos(np.pi * min(1., k / steps))))
    done, best, start = 0, np.inf, time.monotonic()
    while done < steps:
        for h, seen, y in batches(windows, rng, "train" if robot else "clean", turn=True):
            net.train()
            optimizer.zero_grad()
            loss_of(net(h, seen, tau=max(.33, .5 - .17 * done / steps) if sparse else None), y, robot).backward()
            nn.utils.clip_grad_norm_(net.parameters(), 1.)
            optimizer.step()
            schedule.step()
            done += 1
            if done % max(1, steps // 8) == 0 or done == steps:
                net.eval()
                now, brief = error(net, check, noise), error(net, check, noise, 2)
                score = now[0] + (.5 * brief[0] if robot else 0.)
                if score < best:
                    best = score
                    torch.save({"weights": net.state_dict(), "sparse": sparse, "task": task, "seed": seed, "step": done, "validation": now}, path)
                print(f"{done:6d} validation {now[0]:.3f}/{now[1]:.3f}  seen two steps {brief[0]:.3f}/{brief[1]:.3f}  {time.monotonic() - start:.0f} s", flush=True)
            if done >= steps:
                break


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path)
    parser.add_argument("task")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--steps", type=int, default=2000)
    parser.add_argument("--sparse", action="store_true")
    args = parser.parse_args()
    train(args.folder, args.task, args.seed, args.steps, args.sparse)
