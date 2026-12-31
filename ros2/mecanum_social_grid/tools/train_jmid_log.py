"""Train the network of social_profile:=jmid again and keep the loss of every step, for each of the two datasets.

    python tools/train_jmid_log.py train FOLDER Social-STGCNN --epochs 25 7    FOLDER holds train.npz of train_far.py
    python tools/train_jmid_log.py plot  FOLDER                                the figure once more from the CSV files

Network, data, noise and losses are those of train_jmid.py; about 25 and 7 epochs is what the network in use has seen.
The length is counted in steps here and not in minutes, so a faster GPU does the same work in less time.
An epoch is as many scenes as there are. Every batch mixes THÖR-MAGNI and ETH/UCY: the loss of each is that of its scenes.
Every --check steps the averaged weights are scored on places they do not learn from: six sessions and the scene eth.
"""

import argparse
import copy
import csv
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).resolve().parent))
import train_far as base
import train_jmid as jmid

UCY = ("hotel", "univ", "zara1", "zara2")
STAGES = (("diffusion", 1e-3, 64), ("sampling", 3e-4, 24))  # as in train_jmid.train


def batches(scenes, rng, size, train=True):
    """jmid.batches() that also tells which scenes come from ETH/UCY."""
    waiting = {}

    def pack(rows):
        h, y, ucy = (np.stack(z) for z in zip(*rows))
        if train:
            k = np.where(rng.random(len(h)) < .5, np.exp(rng.uniform(np.log(.6), np.log(1.8), len(h))), 1.)
            m = np.stack([k, k * np.where(rng.random(len(h)) < .5, -1, 1)], -1)[:, None, None].astype(np.float32)
            h, y = h * m, y * m
        return h[:, :, -8:], h[:, :, ::4], y, ucy
    for i in rng.permutation(len(scenes)) if train else range(len(scenes)):
        name, past, future = scenes[i]
        keep = np.arange(len(past))
        if train:
            keep = rng.permutation(keep)[:max(1, round(len(keep) * rng.uniform(.3, 1)))]
        keep = keep[:12]
        if not np.isfinite(future[keep]).any():
            continue
        h = base.observed(past[keep], rng, "train" if train else "robot")
        rows = waiting.setdefault(len(keep), [])
        rows.append((h - h.mean((0, 1)), (future[keep] - past[keep][:, -1:]).astype(np.float32), name in UCY + ("eth",)))
        if len(rows) == size:
            yield pack(waiting.pop(len(keep)))
    if not train:
        for rows in waiting.values():
            yield pack(rows)


def tensors(batch, device):
    return [torch.from_numpy(np.ascontiguousarray(x)).to(device) for x in batch]


def produce(queue, scenes, size, seed):
    torch.set_num_threads(1)
    rng = np.random.default_rng(seed)
    while True:
        for batch in batches(scenes, rng, size):
            queue.put(batch)


def feed(scenes, size, seed, device):
    context = torch.multiprocessing.get_context("fork")
    queue = context.Queue(24)
    workers = [context.Process(target=produce, args=(queue, scenes, size, 100 * seed + size + k), daemon=True)
               for k in range(max(2, (os.cpu_count() or 2) - 1))]
    for w in workers:
        w.start()
    try:
        while True:
            yield tensors(queue.get(), device)
    finally:
        for w in workers:
            w.terminate()


# The losses of train_jmid.py before the mean over the batch: value and weight of every scene.

def diffusion_scenes(net, fine, coarse, y, kept):
    context, edge, v, u = net.context(fine, coarse)
    full = torch.isfinite(y).all(-1).all(-1)
    x = (jmid.residual(torch.nan_to_num(y), v, u).flatten(2) @ net.inverse).clamp(-8, 8)[:, None].expand(-1, 4, -1, -1)
    t = torch.randint(1, 101, (len(y), 4), device=y.device)
    t[:, 0], t[:, 1] = 100, 50
    a = kept[t][:, :, None, None]
    p = net.clean(a.sqrt() * x + (1 - a).sqrt() * torch.randn_like(x), t, context, edge)
    return (((p - x)**2).mean(-1) * full[:, None]).sum((1, 2)) / 4, full.sum(1).float()


def energy_scenes(net, fine, coarse, y, kept, draws=8):
    context, edge, v, u = net.context(fine, coarse)
    p = net.path(net.sample(torch.randn(len(y), draws, y.shape[1], jmid.K, device=y.device), context, edge), v, u)
    ok = torch.isfinite(y).all(-1)
    w = ok[:, None].float()

    def scores(q):
        q = (q**2).sum(-1) * w
        scene = torch.sqrt(q.sum((2, 3)) / w.sum((2, 3)).clamp_min(1) + 1e-4).mean(1)
        person = torch.sqrt(q.sum(3) / w.sum(3).clamp_min(1) + 1e-4) * (w.sum(3) > 0)
        return scene, person.sum(2).mean(1)
    scene, person = scores(p - torch.nan_to_num(y)[:, None])
    for k in (1, 2, 3):
        a, b = scores(p - p.roll(k, 1))
        scene, person = scene - a / 6, person - b / 6
    return scene + .5 * person / ok.any(-1).float().sum(1).clamp_min(1), torch.ones(len(y), device=y.device)


LOSS = {"diffusion": diffusion_scenes, "sampling": energy_scenes}


def parts(value, weight, ucy):
    """Sums over the scenes of THÖR-MAGNI and of ETH/UCY: two values, two weights."""
    return torch.stack([value[~ucy].sum(), value[ucy].sum(), weight[~ucy].sum(), weight[ucy].sum()])


@torch.no_grad()
def check(net, held, stage, kept):
    """The same scenes and the same noise every time."""
    devices = [kept.device] if kept.device.type == "cuda" else []
    with torch.random.fork_rng(devices):
        torch.manual_seed(0)
        s = sum(parts(*LOSS[stage](net, *b[:3], kept), b[3]) for b in held)
    return (s[:2] / s[2:]).tolist()


def train(folder, checkout, epochs, seed, every):
    device = "cuda" if torch.cuda.is_available() else "cpu"
    torch.manual_seed(seed)
    scenes = base.thor(folder, False, 3) + base.ucy(checkout, UCY)
    held = [tensors(b, device) for b in batches(base.thor(folder, True, 20) + base.ucy(checkout, ("eth",), 2), np.random.default_rng(0), 64, False)]
    net = jmid.Joint()
    net.basis[:], net.inverse[:] = jmid.components(scenes)
    net.to(device)
    mean, kept = copy.deepcopy(net), jmid.KEPT.to(device)
    n = sum(s[0] in UCY for s in scenes)
    print(f"{len(scenes) - n} scenes of THÖR-MAGNI, {n} of ETH/UCY, {device}", flush=True)
    with open(folder / "loss-steps.csv", "w", newline="") as f, open(folder / "loss-check.csv", "w", newline="") as g:
        log, seen = csv.writer(f), csv.writer(g)
        log.writerow(["stage", "step", "epoch", "all", "thor_magni", "eth_ucy"])
        seen.writerow(["stage", "step", "epoch", "thor_magni_held_out", "eth_held_out"])
        for (stage, rate, size), length in zip(STAGES, epochs):
            per_epoch = len(scenes) / size
            total, start, rows = max(1, round(length * per_epoch)), time.monotonic(), []
            optimizer, source = torch.optim.AdamW(net.parameters(), rate, weight_decay=1e-4), feed(scenes, size, seed, device)
            for step in range(1, total + 1):
                done = (step - 1) / total
                for group in optimizer.param_groups:
                    group["lr"] = rate * (.02 + .49 * (1 + math.cos(math.pi * done))) * min(1, step / 200)
                fine, coarse, y, ucy = next(source)
                value, weight = LOSS[stage](net, fine, coarse, y, kept)
                loss = value.sum() / weight.sum().clamp_min(1)
                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(net.parameters(), 1.)
                optimizer.step()
                rows.append(parts(value.detach(), weight, ucy))
                with torch.no_grad():  # the running mean of the weights is what is kept
                    for a, b in zip(mean.state_dict().values(), net.state_dict().values()):
                        a.lerp_(b, 1 - min(.999, step / (step + 20)))
                if step % every == 0 or step == total:
                    s = torch.stack(rows).cpu().double()
                    first = step - len(s) + 1
                    for k, (a, b, wa, wb) in enumerate(s.tolist()):
                        log.writerow([stage, first + k, f"{(first + k) / per_epoch:.4f}", f"{(a + b) / max(wa + wb, 1):.5f}",
                                      f"{a / wa:.5f}" if wa else "", f"{b / wb:.5f}" if wb else ""])
                    x, z = check(mean, held, stage, kept)
                    seen.writerow([stage, step, f"{step / per_epoch:.4f}", f"{x:.5f}", f"{z:.5f}"])
                    f.flush(), g.flush()
                    a, b, wa, wb = s.sum(0).tolist()
                    left = (time.monotonic() - start) / step * (total - step) / 60
                    if step % (10 * every) == 0 or step == total or step == every:
                        print(f"{stage} epoch {step / per_epoch:.1f}/{length:g} step {step}/{total}  loss {a / max(wa, 1):.4f} THÖR-MAGNI "
                              f"{b / max(wb, 1):.4f} ETH/UCY, held out {x:.4f} {z:.4f}, {left:.1f} min left", flush=True)
                    rows = []
            source.close()
            net.load_state_dict(mean.state_dict())
            torch.save({"joint": True, "state": {k: v.cpu() for k, v in mean.state_dict().items()}}, folder / f"jmid-{stage}.pt")


def plot(folder):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def table(name):
        with open(folder / name) as f:
            return list(csv.DictReader(f))
    steps, seen = table("loss-steps.csv"), table("loss-check.csv")
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    kinds = (("THÖR-MAGNI", "#257de0", "thor_magni"), ("ETH/UCY", "#f47230", "eth_ucy"))
    for j, (stage, title) in enumerate((("diffusion", "Giai đoạn 1 · diffusion loss"), ("sampling", "Giai đoạn 2 · energy loss"))):
        for i, (rows, what) in enumerate(((steps, "khi train, từng bước"), (seen, "trên dữ liệu không được học"))):
            ax, rows = axes[i, j], [r for r in rows if r["stage"] == stage]
            limits = []
            for name, colour, key in kinds:
                key = key if i == 0 else {"thor_magni": "thor_magni_held_out", "eth_ucy": "eth_held_out"}[key]
                x, y = np.array([(float(r["epoch"]), float(r[key])) for r in rows if r[key]]).T
                if i == 0:  # every step pale, and the mean of the steps around it
                    n = max(1, min(201, len(y) // 20 * 2 + 1))
                    smooth = np.convolve(y, np.ones(n), "same") / np.convolve(np.ones(len(y)), np.ones(n), "same")
                    ax.plot(x, y, color=colour, lw=.4, alpha=.25)
                    limits += [np.percentile(y, 1), np.percentile(y, 99), smooth.max()]
                    y = smooth
                ax.plot(x, y, color=colour, lw=2, label=name if i == 0 else {"ETH/UCY": "ETH"}.get(name, name))
            if limits:
                ax.set_ylim(min(limits) * .95, max(limits) * 1.05)
            ax.set_title(f"{title} {what}", loc="left", fontsize=11.5)
            ax.set_xlabel("Epoch")
            ax.grid(color="#e6e6e6", lw=.8)
            ax.spines[["top", "right"]].set_visible(False)
            ax.legend(loc="best", framealpha=.9, edgecolor="none")
    count = {s: sum(r["stage"] == s for r in steps) for s in ("diffusion", "sampling")}
    fig.suptitle("Loss của JMID (nhóm) trên hai bộ dữ liệu", x=.012, ha="left", fontsize=15, fontweight="bold")
    fig.text(.012, .925, f"{count['diffusion']} + {count['sampling']} bước. Hàng trên: nét mờ là từng bước, nét đậm là trung bình trượt. "
             "Hàng dưới: 6 phiên THÖR-MAGNI để riêng và cảnh ETH. Trục dọc không bắt đầu từ 0.", fontsize=10, color="#666666")
    fig.tight_layout(rect=(0, 0, 1, .92))
    fig.savefig(folder / "loss-tung-buoc.png", dpi=160, facecolor="white")
    print(folder / "loss-tung-buoc.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["train", "plot"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("checkout", type=Path, nargs="?")
    parser.add_argument("--epochs", type=float, nargs=2, default=(25., 7.), help="of the two stages")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--check", type=int, default=100, help="steps between two scores on what is held out")
    args = parser.parse_args()
    if args.command == "train":
        if args.checkout is None:
            parser.error("needs the Social-STGCNN checkout")
        train(args.folder, args.checkout, args.epochs, args.seed, args.check)
    plot(args.folder)
