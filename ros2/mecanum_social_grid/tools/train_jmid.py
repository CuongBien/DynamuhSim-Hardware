"""Train the joint diffusion network of social_profile:=jmid. Offline only, needs PyTorch, onnx and onnxruntime.

    python tools/train_far.py  data   FOLDER                 THÖR-MAGNI train days as 10 Hz tracks (see there)
    python tools/train_jmid.py train  FOLDER Social-STGCNN   GPU if PyTorch has one: 12 minutes of diffusion, 14 of sampling
    python tools/train_jmid.py export FOLDER                 jmid.onnx, parity with PyTorch and its SHA-256
    python tools/train_jmid.py score  FOLDER Social-STGCNN   accuracy, and whether a robot would meet somebody

After JMID (Samavi et al., RA-L 2025, arXiv 2503.08858, MIT code sepsamavi/safe-interactive-crowdnav): one diffusion process
for the future of everybody in the scene, their noise schedule of 100 steps, and DDIM with two of them. Four differences:
  one token per person instead of one per person and time step, so 12 people take 12 tokens and not 144;
  ten smooth components (PCA) of the change from walking straight on, in the person's own frame, instead of 24 numbers;
  the network predicts the clean future instead of the noise;
  after the diffusion loss the two sampling steps are trained as they are used, with the energy score: a proper score
  of the whole scene and of each person. Two untrained steps spread the scenarios only half as wide as people really go.
Same sessions, hold-out and robot noise as train_far.py. The validation and test days are not read here.
"""

import argparse
import hashlib
import math
from pathlib import Path
import sys
import time

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).resolve().parent))
import train_far as base

T, K, S = 12, 10, 20  # predictions 0.4 s apart, components per person, scenarios
KEPT = torch.cumprod(1 - torch.cat([torch.zeros(1), torch.linspace(1e-4, 5e-2, 100)]), 0)  # signal left after each step
STEPS = ((100, 50), (50, 0))


# Network

def times(x):
    return (torch.arange(1, T + 1, device=x.device) * .4)[:, None]


def motion(fine):
    """Velocity over 0.7 s (least squares), speed and heading. fine: B x N x 8 x 2 at 10 Hz."""
    k = (torch.arange(8., device=fine.device) - 3.5) / 4.2
    v = (fine * k[:, None]).sum(2)
    speed = torch.sqrt((v * v).sum(-1, keepdim=True) + 1e-6)
    return v, speed, v / speed


def turn(x, u):
    """World to the frame with x along u."""
    return torch.stack([x[..., 0] * u[..., 0] + x[..., 1] * u[..., 1], x[..., 1] * u[..., 0] - x[..., 0] * u[..., 1]], -1)


def back(x, u):
    return torch.stack([x[..., 0] * u[..., 0] - x[..., 1] * u[..., 1], x[..., 0] * u[..., 1] + x[..., 1] * u[..., 0]], -1)


def residual(y, v, u):
    """Future displacement B x N x 12 x 2 as the change from walking straight on, in the person's own frame."""
    return turn(y - v[:, :, None] * times(y), u[:, :, None])


class Layer(nn.Module):
    """Attention between people. What person n sees of person m also depends on where m is as seen by n."""

    def __init__(self, d, heads=4):
        super().__init__()
        self.h, self.e = heads, d // heads
        self.q, self.kv, self.ekv, self.o = nn.Linear(d, d), nn.Linear(d, 2 * d), nn.Linear(d, 2 * d), nn.Linear(d, d)
        self.n1, self.n2 = nn.LayerNorm(d), nn.LayerNorm(d)
        self.f = nn.Sequential(nn.Linear(d, 2 * d), nn.GELU(), nn.Linear(2 * d, d))

    def forward(self, x, edge, alone=False):  # x: B x S x N x d, edge: B x N x N x d
        b, s, n, d = x.shape
        y = self.n1(x)
        q = self.q(y).reshape(b, s, n, self.h, self.e)
        k, v = self.kv(y).reshape(b, s, n, 2, self.h, self.e).unbind(3)
        ek, ev = self.ekv(edge).reshape(b, n, n, 2, self.h, self.e).unbind(3)
        w = (torch.einsum("bsnhe,bsmhe->bshnm", q, k) + torch.einsum("bsnhe,bnmhe->bshnm", q, ek)) / math.sqrt(self.e)
        if alone:
            w = w - 1e4 * (1 - torch.eye(n, device=x.device))
        w = torch.softmax(w, -1)
        z = torch.einsum("bshnm,bsmhe->bsnhe", w, v) + torch.einsum("bshnm,bnmhe->bsnhe", w, ev)
        x = x + self.o(z.reshape(b, s, n, d))
        return x + self.f(self.n2(x))


class Joint(nn.Module):
    """joint=False is the ablation: everybody still sees the others' past, but the futures are drawn one by one."""

    def __init__(self, d=96, layers=3, components=K, joint=True):
        super().__init__()
        self.K, self.joint = components, joint
        self.hist = nn.Sequential(nn.Linear(29, 2 * d), nn.GELU(), nn.Linear(2 * d, d))
        self.edge = nn.Sequential(nn.Linear(9, d), nn.GELU(), nn.Linear(d, d))
        self.enc, self.x, self.t = Layer(d), nn.Linear(components, d), nn.Parameter(torch.zeros(101, d))
        self.layers, self.n, self.out = nn.ModuleList(Layer(d) for _ in range(layers)), nn.LayerNorm(d), nn.Linear(d, components)
        nn.init.zeros_(self.out.weight)
        nn.init.zeros_(self.out.bias)
        self.register_buffer("basis", torch.zeros(components, 2 * T))
        self.register_buffer("inverse", torch.zeros(2 * T, components))

    def context(self, fine, coarse):
        v, speed, u = motion(fine)
        a = turn(fine[:, :, 1:] - fine[:, :, :-1], u[:, :, None]) * 10
        b = turn(coarse[:, :, 1:] - coarse[:, :, :-1], u[:, :, None]) * 2.5
        c = self.hist(torch.cat([a.flatten(2), b.flatten(2), speed], -1))
        p, mine = fine[:, :, -1], u[:, :, None]
        r, w = p[:, None] - p[:, :, None], v[:, None] - v[:, :, None]
        d = torch.sqrt((r * r).sum(-1, keepdim=True) + 1e-6)
        e = self.edge(torch.cat([turn(r, mine) / 3, turn(u[:, None] + 0 * r, mine), turn(w, mine), d / 3, 1 / (d + .3),
                                 (d < .01).float()], -1))
        return self.enc(c[:, None], e)[:, 0], e, v, u

    def clean(self, x, t, context, edge):
        """The clean future as seen from the noisy one x (B x S x N x K). t: a step, or one per scene and scenario."""
        y = self.x(x) + context[:, None] + (self.t[t] if isinstance(t, int) else self.t[t][:, :, None])
        for layer in self.layers:
            y = layer(y, edge, not self.joint)
        return self.out(self.n(y))

    def sample(self, x, context, edge):
        for t, after in STEPS:
            a, b = float(KEPT[t]), float(KEPT[after])
            p = self.clean(x, t, context, edge)
            x = math.sqrt(b) * p + math.sqrt((1 - b) / (1 - a)) * (x - math.sqrt(a) * p) if after else p
        return x

    def path(self, x, v, u):
        """Components to the displacement from the last position, world axes: B x S x N x 12 x 2."""
        r = (x @ self.basis).reshape(*x.shape[:-1], T, 2)
        return back(r, u[:, None, :, None]) + v[:, None, :, None] * times(x)

    def forward(self, fine, coarse, noise):  # N x 8 x 2 twice and S x N x K, for ONNX
        context, edge, v, u = self.context(fine[None], coarse[None])
        return self.path(self.sample(noise[None], context, edge), v, u)[0]


# Data

def batches(scenes, rng, size, noise="train"):
    """fine, coarse and future of scenes with the same number of people. Training drops people, mirrors and changes speed."""
    waiting, train = {}, noise == "train"

    def pack(rows):
        h, y = (np.stack(z) for z in zip(*rows))
        if train:
            k = np.where(rng.random(len(h)) < .5, np.exp(rng.uniform(np.log(.6), np.log(1.8), len(h))), 1.)
            m = np.stack([k, k * np.where(rng.random(len(h)) < .5, -1, 1)], -1)[:, None, None].astype(np.float32)
            h, y = h * m, y * m
        return h[:, :, -8:], h[:, :, ::4], y
    for i in rng.permutation(len(scenes)) if train else range(len(scenes)):
        _, past, future = scenes[i]
        keep = np.arange(len(past))
        if train:
            keep = rng.permutation(keep)[:max(1, round(len(keep) * rng.uniform(.3, 1)))]
        keep = keep[:12]
        if not np.isfinite(future[keep]).any():
            continue
        h = base.observed(past[keep], rng, noise)
        rows = waiting.setdefault(len(keep), [])
        rows.append((h - h.mean((0, 1)), (future[keep] - past[keep][:, -1:]).astype(np.float32)))
        if len(rows) == size:
            yield pack(waiting.pop(len(keep)))
    for rows in waiting.values() if not train else ():
        yield pack(rows)


def produce(queue, scenes, size, seed):
    torch.set_num_threads(1)
    rng = np.random.default_rng(seed)
    while True:
        for batch in batches(scenes, rng, size):
            queue.put(batch)


def feed(scenes, size, seed, device):
    """Batches from two worker processes."""
    context = torch.multiprocessing.get_context("fork")
    queue = context.Queue(12)
    workers = [context.Process(target=produce, args=(queue, scenes, size, 100 * seed + size + k), daemon=True) for k in range(2)]
    for w in workers:
        w.start()
    try:
        while True:
            yield tuple(torch.from_numpy(np.ascontiguousarray(x)).to(device) for x in queue.get())
    finally:
        for w in workers:
            w.terminate()


def components(scenes):
    """Ten main ways in which people leave the straight line, scaled to unit variance."""
    rows = []
    for fine, _, y in batches(scenes, np.random.default_rng(0), 64):
        v, _, u = motion(torch.from_numpy(np.ascontiguousarray(fine)))
        r = residual(torch.from_numpy(np.ascontiguousarray(y)), v, u).flatten(2).reshape(-1, 2 * T)
        rows.append(r[torch.isfinite(r).all(1)])
    r = torch.cat(rows).double()
    values, vectors = torch.linalg.eigh(r.T @ r / len(r))
    scale, vectors = values.flip(0)[:K].sqrt(), vectors.flip(1)[:, :K]
    return (vectors * scale).T.float(), (vectors / scale).float()


# Losses

def diffusion_loss(net, fine, coarse, y, kept):
    context, edge, v, u = net.context(fine, coarse)
    full = torch.isfinite(y).all(-1).all(-1)
    x = (residual(torch.nan_to_num(y), v, u).flatten(2) @ net.inverse).clamp(-8, 8)[:, None].expand(-1, 4, -1, -1)
    t = torch.randint(1, 101, (len(y), 4), device=y.device)
    t[:, 0], t[:, 1] = 100, 50  # half of the time the two steps that are used
    a = kept[t][:, :, None, None]
    p = net.clean(a.sqrt() * x + (1 - a).sqrt() * torch.randn_like(x), t, context, edge)
    return (((p - x)**2).mean(-1) * full[:, None]).sum() / full.sum().clamp_min(1) / 4


def energy_loss(net, fine, coarse, y, draws=8):
    """Distance of the scenarios to the truth, less half the distance between scenarios: for the scene and per person."""
    context, edge, v, u = net.context(fine, coarse)
    p = net.path(net.sample(torch.randn(len(y), draws, y.shape[1], K, device=y.device), context, edge), v, u)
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
    return (scene + .5 * person / ok.any(-1).float().sum(1).clamp_min(1)).mean()


def train(folder, checkout, seed, minutes, joint):
    device = "cuda" if torch.cuda.is_available() else "cpu"
    torch.manual_seed(seed)
    scenes = base.thor(folder, False, 3) + base.ucy(checkout, ("hotel", "univ", "zara1", "zara2"))
    net = Joint(joint=joint)
    net.basis[:], net.inverse[:] = components(scenes)
    net.to(device)
    kept, mean = KEPT.to(device), {k: v.clone() for k, v in net.state_dict().items()}
    print(f"{len(scenes)} scenes, {sum(p.numel() for p in net.parameters())} parameters, {device}", flush=True)
    for stage, limit, rate, size in (("diffusion", minutes[0], 1e-3, 64), ("sampling", minutes[1], 3e-4, 24)):
        optimizer, start, steps, shown, losses = torch.optim.AdamW(net.parameters(), rate, weight_decay=1e-4), time.monotonic(), 0, 0, []
        for fine, coarse, y in feed(scenes, size, seed, device):
            done = (time.monotonic() - start) / 60 / limit
            if done >= 1:
                break
            for group in optimizer.param_groups:
                group["lr"] = rate * (.02 + .49 * (1 + math.cos(math.pi * done))) * min(1, (steps + 1) / 200)
            loss = diffusion_loss(net, fine, coarse, y, kept) if stage == "diffusion" else energy_loss(net, fine, coarse, y)
            optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 1.)
            optimizer.step()
            steps += 1
            losses.append(loss.detach())
            with torch.no_grad():  # the running mean of the weights is what is kept
                for key, value in net.state_dict().items():
                    mean[key].lerp_(value, 1 - min(.999, steps / (steps + 20)))
            if done * 8 >= shown + 1:
                shown, losses = shown + 1, print(f"{stage} {100 * done:3.0f} % {steps} {torch.stack(losses).mean():.4f}", flush=True) or []
        net.load_state_dict(mean)
        torch.save({"joint": joint, "state": {k: v.cpu() for k, v in mean.items()}}, folder / f"jmid-{stage}.pt")


# Export and score

def load(folder):
    saved = torch.load(folder / "jmid-sampling.pt", weights_only=True)
    net = Joint(joint=saved["joint"])
    net.load_state_dict(saved["state"])
    return net.eval()


def export(folder):
    import onnx
    import onnxruntime as ort

    net, path, rng, names = load(folder), folder / "jmid.onnx", np.random.default_rng(0), ("fine", "coarse", "noise")

    def example(n):
        p, v, t = rng.uniform(-4, 4, (n, 1, 2)), rng.normal(0, .7, (n, 1, 2)), np.arange(-7, 1)[:, None]
        return [torch.from_numpy(x.astype(np.float32)) for x in (p + v * t * .1, p + v * t * .4, rng.normal(size=(S, n, K)))]
    with torch.no_grad():
        torch.onnx.export(net, tuple(example(3)), str(path), input_names=list(names), output_names=["paths"], opset_version=17,
                          dynamo=False, dynamic_axes={"fine": {0: "n"}, "coarse": {0: "n"}, "noise": {1: "n"}, "paths": {1: "n"}})
        onnx.checker.check_model(str(path))
        run = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        for n in range(1, 13):
            x = example(n)
            np.testing.assert_allclose(run.run(None, {k: v.numpy() for k, v in zip(names, x)})[0], net(*x).numpy(), atol=1e-4)
    print("PyTorch/ONNX parity N=1..12 OK", hashlib.sha256(path.read_bytes()).hexdigest())


def score(folder, checkout):
    """Held-out sessions and the scene eth with the robot's noise. softness() of social_v4.hpp is the best one here."""
    net = load(folder)
    noise = np.random.default_rng(0).standard_normal((S, 12, K)).astype(np.float32)
    grid = [(a, b) for a in (.02, .05, .10, .15) for b in (0., .03, .06, .10, .15)]
    at = np.arange(36) * .1
    for label, scenes in (("held-out sessions", base.thor(folder, True, 20)), ("unseen place (eth)", base.ucy(checkout, ("eth",), 2))):
        rng, errors, scene, mixed, chance, met = np.random.default_rng(0), [], [], [], [], []
        for fine, coarse, y in batches(scenes, rng, 1, "robot"):
            ok = np.isfinite(y[0]).all((1, 2))
            if not ok.any():
                continue
            with torch.no_grad():
                p = net(*(torch.from_numpy(np.ascontiguousarray(z)) for z in (fine[0], coarse[0], noise[:, :len(ok)]))).numpy()[:, ok]
            truth = y[0][ok]
            errors.append(np.linalg.norm(p.mean(0) - truth, axis=-1)[:, [2, 5, 8, 11]])
            scene.append(np.linalg.norm(p - truth, axis=-1).mean((1, 2)).min())
            swapped = np.stack([p[rng.permutation(S), j] for j in range(len(truth))], 1)
            mixed.append(np.linalg.norm(swapped - truth, axis=-1).mean((1, 2)).min())

            def smooth(q):  # 0..3.5 s every 0.1 s
                q = fine[0, ok, -1][:, None] + np.concatenate([0 * q[..., :1, :], q], -2)
                i = np.minimum((at / .4).astype(int), 11)
                return q[..., i, :] + (q[..., i + 1, :] - q[..., i, :]) * (at / .4 - i)[:, None]
            real, drawn = smooth(truth), smooth(p)
            for _ in range(10):  # a robot at 0.48 m/s somewhere near one of them
                a, b = rng.uniform(-np.pi, np.pi, 2)
                walk = real[rng.integers(len(real)), 0] + rng.uniform(.9, 4) * np.array([np.cos(a), np.sin(a)])
                walk = walk + .48 * at[:, None] * np.array([np.cos(b), np.sin(b)])
                d = np.linalg.norm(real - walk, axis=-1)
                if d[:, 0].min() > .8:
                    z = .65 - np.linalg.norm(drawn - walk, axis=-1)
                    chance.append([float(torch.special.ndtr(torch.from_numpy((z / (s + g * at)).max((1, 2)))).mean()) for s, g in grid])
                    met.append(d.min() < .65)
        brier = ((np.array(chance) - np.array(met)[:, None])**2).mean(0)
        k = int(brier.argmin())
        print(f"{label}: cm at 1.2 2.4 3.6 4.8 s {(100 * np.concatenate(errors).mean(0)).round(1)}, best scenario of the scene "
              f"{100 * np.mean(scene):.1f} cm, {100 * np.mean(mixed):.1f} with mixed scenarios, Brier score of meeting somebody "
              f"{brier[grid.index((.05, .06))]:.4f} with softness .05 + .06 t, best {brier[k]:.4f} with {grid[k]}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["train", "export", "score"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("checkout", type=Path, nargs="?")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--minutes", type=float, nargs=2, default=(12., 14.))
    parser.add_argument("--alone", action="store_true", help="ablation: draw everybody's future independently")
    args = parser.parse_args()
    if args.command != "export" and args.checkout is None:
        parser.error("needs the Social-STGCNN checkout")
    if args.command == "train":
        train(args.folder, args.checkout, args.seed, args.minutes, not args.alone)
    elif args.command == "export":
        export(args.folder)
    else:
        score(args.folder, args.checkout)
