"""Test on one public recording that no network here was trained on: the scene ETH of BIWI Walking Pedestrians.

    eth_benchmark.py download FOLDER                      360 people, 12.9 minutes, checked by SHA-256
    eth_benchmark.py forecast FOLDER                      errors of the forecasts, the usual 3.2 s seen and 4.8 s ahead
    eth_benchmark.py drive    FOLDER --program optimizer_probe [--shard k/n]     the robot among these people, see world.py
    eth_benchmark.py report   FOLDER                      tables of both as JSON and CSV

hotel, univ, zara1 and zara2 are no test: JMID and the far networks learned from them.
Papers use a copy of ETH whose rows are 10 video frames apart but count as 0.4 s, so people move 1.67 times too fast (SR-LSTM,
arXiv 1903.02793). "paper" is that copy, to compare with published numbers. "real" is the original, 6 frames = 0.4 s.
Definitions: docs/DO_TREN_ETH.md.
"""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import pickle
import sys
import tarfile
import tempfile
import urllib.request

import numpy as np

PKG = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(PKG / "tools/ablation"), str(PKG / "test"), str(PKG / "scripts"), str(PKG.parent / "dynamuhsim_navigation")]
import world  # noqa: E402

FILES = {
    "ewap_dataset_full.tgz": ("https://data.vision.ee.ethz.ch/cvl/aem/ewap_dataset_full.tgz",
                              "403f0afc64f2635a28dd7960ede97fde947c38335f3c0fb131a260b4d2ffd203"),
    "biwi_eth.txt": ("https://raw.githubusercontent.com/abduallahmohamed/Social-STGCNN/333d3a57b4d2705e129b21aefefa09c79b2b9ae1/"
                     "datasets/eth/test/biwi_eth.txt", "cf8d3fd342a15f409ebc2a1fc76b91a0f06390bd21f1e11410f3859331ab082b")}
PARTS = ("obsmat.txt", "map.png", "H.txt")
SEEN, AHEAD, DT, K = 8, 12, 0.4, 20
FPS = 15.0
CHI80 = -2 * np.log(0.2)
CLOSE = 0.2  # two people of 0.1 m radius, Weng et al. 2023
MISS = 2.0
DRAWS = 200  # for the density of the likelihood
BLOCK_S = 30.0


# Data

def download(folder):
    folder.mkdir(parents=True, exist_ok=True)
    for name, (url, digest) in FILES.items():
        path = folder / name
        if not path.is_file():
            with urllib.request.urlopen(url, timeout=120) as reply:
                path.write_bytes(reply.read())
        found = hashlib.sha256(path.read_bytes()).hexdigest()
        if found != digest:
            raise ValueError(f"{path}: SHA-256 {found}, expected {digest}")
    with tarfile.open(folder / "ewap_dataset_full.tgz") as tar:
        for part in PARTS:
            (folder / part).write_bytes(tar.extractfile(f"ewap_dataset/seq_eth/{part}").read())
    print("ETH ready in", folder)


def rows(folder, copy):
    """Frame, person, x, y."""
    if copy == "paper":
        return np.loadtxt(folder / "biwi_eth.txt")
    return np.loadtxt(folder / "obsmat.txt")[:, [0, 1, 2, 4]]


def windows(table):
    """(start in seconds, IDs, N x 20 x 2) for everybody who is there for all 20 positions, one window per position."""
    frames = np.unique(table[:, 0])
    at = [{int(r[1]): r[2:] for r in table[table[:, 0] == f]} for f in frames]
    out = []
    for i in range(len(frames) - SEEN - AHEAD + 1):
        ids = sorted(set.intersection(*(set(a) for a in at[i:i + SEEN + AHEAD])))
        if ids:
            out.append(((frames[i] - frames[0]) / FPS, ids, np.array([[at[j][p] for j in range(i, i + SEEN + AHEAD)] for p in ids])))
    return out


def fine(h):
    """The last 0.7 s every 0.1 s, on the straight lines between the positions seen. Nothing from the future."""
    step = SEEN - 1 + np.arange(-7, 1) * 0.25
    low = np.floor(step).astype(int).clip(0, SEEN - 2)
    u = (step - low)[None, :, None]
    return h[:, low] * (1 - u) + h[:, low + 1] * u


# Forecasts: h (N x 8 x 2) and, where it was recorded, the last 0.7 s at 10 Hz (near) to the single path N x 12 x 2, 20 samples 20 x N x 12 x 2, many samples, covariance N x 12 x 2 x 2

class Straight:
    """Constant velocity of the last step. Samples turn it by 25 degrees, OUR-S of Schoeller et al. 2020."""

    def __call__(self, h, ids, rng, near=None):
        v = h[:, -1] - h[:, -2]
        steps = np.arange(1, AHEAD + 1)[:, None]

        def draw(n):
            a = np.radians(rng.normal(0, 25, (n, len(h))))
            c, s = np.cos(a), np.sin(a)
            turned = np.stack([c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1]], -1)
            return h[:, -1][None, :, None] + turned[:, :, None] * steps
        many = draw(DRAWS)
        return h[:, -1:] + v[:, None] * steps, draw(K), many, spread(many)


class Stgcnn:
    """The authors' checkpoint, sampled as in their test.py: every step on its own."""

    def __init__(self, models):
        from stgcnn_core import ETH, Predictor

        self.net = Predictor(models / ETH.filename, "cpu")

    def __call__(self, h, ids, rng, near=None):
        _, p = self.net.params(h)
        mean = p[:2].transpose(2, 1, 0).astype(float)
        sx, sy, rho = np.exp(p[2]).T, np.exp(p[3]).T, np.tanh(p[4]).T

        def draw(n):
            a, b = rng.standard_normal((2, n, *sx.shape))
            step = mean + np.stack([sx * a, sy * (rho * a + np.sqrt(1 - rho**2) * b)], -1)
            return h[:, -1][None, :, None] + step.cumsum(2)
        many = draw(DRAWS)
        return h[:, -1:] + mean.cumsum(1), draw(K), many, spread(many)


class TwoNetworks:
    """dual and near_far as the node calls them. A sample is off by the same number of deviations all the way."""

    def __init__(self, models, name):
        from stgcnn_core import PROFILES, DualPredictor

        self.predict = DualPredictor(models, "cpu", PROFILES[name])

    def __call__(self, h, ids, rng, near=None):
        from tracking import recent_motion

        near = fine(h) if near is None else near
        motion = [recent_motion(x) for x in near]
        mean, cov, _ = self.predict(near, h, [m[0] for m in motion], [m[1] for m in motion])
        mean, cov = mean[:, 4::4], cov[:, 4::4]
        root = np.linalg.cholesky(cov)
        many, few = (mean + np.einsum("ntij,snj->snti", root, rng.standard_normal((n, len(h), 2))) for n in (DRAWS, K))
        return mean, few, many, cov


class Joint:
    """JMID as on the robot. alone: nobody else is in the scene, which takes the interaction away."""

    def __init__(self, models, alone=False):
        from stgcnn_core import JointPredictor

        self.predict, self.alone = JointPredictor(models, "cpu"), alone

    def __call__(self, h, ids, rng, near=None):
        if self.alone and len(h) > 1:
            parts = [self(h[i:i + 1], ids[i:i + 1], rng, None if near is None else near[i:i + 1]) for i in range(len(h))]
            return tuple(np.concatenate([p[j] for p in parts], axis) for j, axis in enumerate((0, 1, 1, 0)))
        near = fine(h) if near is None else near
        mean, cov, held = self.predict(near, h, None, None, ids)
        few = self.predict.scenarios[:, :, 1:]
        many = []
        for _ in range(DRAWS // K):
            x = self.predict.far(near, h, rng.standard_normal((K, len(h), 10)))
            x[:, held] -= x[:, held].mean(0)
            many.append(h[:, -1:] + x)
        return mean[:, 4::4], few, np.concatenate(many), cov[:, 4::4]


def spread(samples):
    d = samples - samples.mean(0)
    return np.einsum("snti,sntj->ntij", d, d) / (len(samples) - 1) + 1e-6 * np.eye(2)


# Scores of one window, one value per person

def likelihood(samples, truth):
    """Negative log density of the truth under a Gaussian kernel density of the samples, mean over the steps, at most 20."""
    n = len(samples)
    cov = (spread(samples) + 1e-4 * np.eye(2)) * n**(-1 / 3)  # Scott's rule in two dimensions
    d = truth - samples
    q = np.einsum("snti,ntij,sntj->snt", d, np.linalg.inv(cov), d) / 2
    low = q.min(0)
    log = -low + np.log(np.exp(low - q).sum(0) / n) - np.log(2 * np.pi * np.sqrt(np.linalg.det(cov)))
    return -np.maximum(log, -20).mean(1)


def meets(paths):
    """Share of the samples (S x N x 12 x 2) in which each person comes within 0.2 m of somebody else."""
    n = paths.shape[1]
    if n < 2:
        return np.zeros(n)
    d = np.linalg.norm(paths[:, :, None] - paths[:, None], axis=-1)
    d[:, np.arange(n), np.arange(n)] = np.inf
    return (d.min((2, 3)) < CLOSE).mean(0)


def score(forecast, truth):
    mean, few, many, cov = forecast
    one, e = np.linalg.norm(mean - truth, axis=-1), np.linalg.norm(few - truth, axis=-1)
    d = truth - mean
    inside = np.einsum("nti,ntij,ntj->nt", d, np.linalg.inv(cov), d) <= CHI80
    n = np.ones(len(truth))
    return {"ADE": one.mean(1), "FDE": one[:, -1], "minADE20": e.mean(2).min(0), "minFDE20": e[:, :, -1].min(0),
            "JADE20": n * e.mean((1, 2)).min(), "JFDE20": n * e[:, :, -1].mean(1).min(), "miss_2m": e[:, :, -1].min(0) > MISS,
            "people_meet": meets(few), "NLL": likelihood(many, truth), "inside_80": inside.mean(1),
            **{f"FDE_{(k + 1) * DT:.1f}s": one[:, k] for k in (2, 5, 8) if k < one.shape[1] - 1}}


def networks(models):
    return {"constant velocity": Straight(), "Social-STGCNN": Stgcnn(models), "dual": TwoNetworks(models, "dual"),
             "near_far": TwoNetworks(models, "near_far"), "jmid": Joint(models), "jmid without the others": Joint(models, True)}


def forecast(folder, models, copies):
    names = networks(models)
    for copy in copies:
        found, out = windows(rows(folder, copy)), {n: [] for n in names}
        facts = {"block": [], "people": [], "person": [], "really_meet": []}
        for start, ids, x in found:
            facts["block"] += [int(start // BLOCK_S)] * len(ids)
            facts["people"] += [len(ids)] * len(ids)
            facts["person"] += ids
            facts["really_meet"] += list(meets(x[None, :, SEEN:]))
        for name, model in names.items():
            rng = np.random.default_rng(0)
            for start, ids, x in found:
                out[name].append(score(model(x[:, :SEEN], ids, rng), x[:, SEEN:]))
            print(copy, name, len(found), "windows", flush=True)
        saved = {f"{n}|{k}": np.concatenate([np.asarray(s[k], float) for s in out[n]]) for n in out for k in out[n][0]}
        np.savez_compressed(folder / f"forecast-{copy}.npz", **saved, **{f"facts|{k}": np.array(v) for k, v in facts.items()})


# Drives

SHIFT = np.array([4.0, 1.0])  # of the recording into the map, which starts at 0
SIZE = (19.0, 14.5)
CENTRE, HALF_ROUTE = np.array([5.4, 5.4]), 4.0  # the middle of where people walk
ROUTES = {"with the flow": 0.0, "against the flow": np.pi, "across, up": np.pi / 2, "across, down": -np.pi / 2}
LIMIT = 45.0


class Place(world.World):
    """The walls of the authors' obstacle map."""

    def __init__(self, folder):
        from PIL import Image
        from scipy.ndimage import binary_closing, distance_transform_edt

        super().__init__(SIZE)
        row, col = np.nonzero(np.asarray(Image.open(folder / "map.png").convert("L")) > 127)
        p = np.loadtxt(folder / "H.txt") @ np.stack([row, col, np.ones(len(row))])
        xy = (p[:2] / p[2]).T + SHIFT
        xy = xy[((xy > 0) & (xy < SIZE)).all(1)]
        self.map[self.cell(xy)] = True
        self.map |= binary_closing(self.map, np.ones((3, 3)), iterations=2)
        self.real = self.map.copy()
        self.away = distance_transform_edt(~self.real) * world.RES


class Recorded:
    """Somebody of the recording. They were there before the robot and do not see it."""

    bothered = 0.0

    def __init__(self, t, xy):
        self.t, self.path, self.xy, self.v = t, xy, np.array([-50.0, -50.0]), np.zeros(2)

    def step(self, t, robot, others, place):
        if not self.t[0] <= t <= self.t[-1]:
            self.xy, self.v = np.array([-50.0, -50.0]), np.zeros(2)
            return
        i = min(int(np.searchsorted(self.t, t, "right")) - 1, len(self.t) - 2)
        self.v = (self.path[i + 1] - self.path[i]) / (self.t[i + 1] - self.t[i])
        self.xy = self.path[i] + self.v * (t - self.t[i])


def scenes(folder):
    """Every 30 s of the recording on each of the four routes, 7.5 s apart. None is left out. Yields what is known of a scene, and the scene."""
    place = Place(folder)
    table = rows(folder, "real")
    t = (table[:, 0] - table[0, 0]) / FPS
    tracks = [(t[m], table[m, 2:] + SHIFT) for p in np.unique(table[:, 1]) if (m := table[:, 1] == p).sum() > 1]
    for i, (name, yaw) in enumerate(ROUTES.items()):
        way = HALF_ROUTE * np.array([np.cos(yaw), np.sin(yaw)])
        for begin in np.arange(7.5 * i, t[-1] - LIMIT, 30.0):
            people = [Recorded(a - begin, xy) for a, xy in tracks if a[0] <= begin + LIMIT and a[-1] >= begin]
            yield {"begin": begin}, (name, place, people, (*(CENTRE - way + SHIFT), yaw), CENTRE + way + SHIFT)


def settings():
    from dynamuhsim_control import social

    return {"no AI": ("none", 0.0, {}), "dual": ("dual", 0.0, {}), "near_far": ("near_far", 2.5, social.NEAR_FAR),
            "jmid": ("jmid", 2.5, social.JMID), "jmid_risk": ("jmid", 2.5, social.JMID_RISK)}


def drives(folder, scenes, models, program, shard, domain):
    """Every configuration in every scene of this shard. scenes() yields them anew."""
    k, n = map(int, shard.split("/"))
    os.environ.update(ROS_DOMAIN_ID=str(domain + k), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    out, forecasters = [], {}
    with tempfile.TemporaryDirectory() as temporary, open(folder / f"drive-{k}.log", "wb") as log:
        for i, (label, (profile, memory_s, extra)) in enumerate(settings().items()):
            forecaster = None
            if profile != "none":
                forecaster = forecasters.get(profile) or forecasters.setdefault(profile, world.Forecaster(models, profile))
                forecaster.memory_s = memory_s
            controller = world.Controller(program, temporary, i, extra, log)
            for j, (facts, scene) in enumerate(scenes()):
                if j % n == k:
                    row = world.drive(controller, forecaster, scene, j, LIMIT)
                    out.append({"configuration": label, **facts, "straight": float(np.linalg.norm(scene[4] - np.array(scene[3][:2]))), **row})
            controller.close()
            print(label, len(out), flush=True)
    with open(folder / f"drive-{k}.pkl", "wb") as handle:
        pickle.dump(out, handle)


def judge(row):
    """Measures of Francis et al. 2025, table I, for one drive."""
    g, reach = row["log"], 0.25 + 0.13  # body of a person and half the width of the robot
    pose, people = g["pose"][:, :2], g["people"]
    n = len(pose)
    v = np.diff(pose, axis=0) / world.DT
    d = np.linalg.norm(people - pose[:, None], axis=-1).min(1) if people.shape[1] else np.full(n, 99.0)
    speed = np.linalg.norm(v, axis=1)
    acceleration = np.diff(g["speed"][:, :2], axis=0) / world.DT
    r, w = people[1:] - pose[1:, None], np.diff(people, axis=0) / world.DT - v[:, None]
    here = np.abs(people[1:]).max(-1) < 40
    here &= np.abs(people[:-1]).max(-1) < 40
    a, b, c = (w**2).sum(-1), (r * w).sum(-1), (r**2).sum(-1) - reach**2
    under = b**2 - a * c
    with np.errstate(all="ignore"):
        ttc = np.where(here & (c > 0) & (b < 0) & (under > 0), (-b - np.sqrt(np.maximum(under, 0))) / a, np.inf)
    ttc = np.where(here & (c <= 0), 0.0, ttc)
    length, straight = float(np.linalg.norm(np.diff(pose, axis=0), axis=1).sum()), row.get("straight", 2 * HALF_ROUTE) - 0.2
    touched, arrived = bool(row["hits_person"] > 0), row["arrived"] is not None
    success = arrived and not touched and not row["hits_wall"]
    return {"success": success, "touches_person": touched, "person_reaches_robot": bool((g["gap_person"] < 0).any()), "touches_wall": bool(row["hits_wall"] > 0),
            "timeout": not arrived, "time_s": row["arrived"] if arrived else row["limit"], "path_m": length,
            "SPL": success * straight / max(length, straight), "still_s": float((speed < 0.05).sum() * world.DT),
            "nearest_m": float(min(d.min(), 6.0)), "PSC_0.5m": float((d >= 0.5).mean()), "within_1.2m_s": float((d < 1.2).sum() * world.DT),
            "TTC_min_s": float(min(ttc.min(initial=np.inf), 10.0)), "TTC_below_1s_s": float((ttc.min(1, initial=np.inf) < 1).sum() * world.DT),
            "acceleration": float(np.linalg.norm(acceleration, axis=1).mean()),
            "jerk": float(np.sqrt((np.diff(acceleration, axis=0)**2).sum(1).mean()) / world.DT), "ms_p95": float(np.percentile(g["ms"][g["ms"] > 0], 95))}


# Report

def interval(values, block, base=None, repeats=4000):
    """Mean and 95 % interval over blocks of 30 s. With base: of the difference on the same windows or scenes."""
    x = np.asarray(values, float) - (0 if base is None else np.asarray(base, float))
    blocks, index = np.unique(block, return_inverse=True)
    total, count = np.bincount(index, x), np.bincount(index)
    pick = np.random.default_rng(0).integers(0, len(blocks), (repeats, len(blocks)))
    draws = total[pick].sum(1) / count[pick].sum(1)
    return [float(x.mean()), *np.percentile(draws, [2.5, 97.5]).tolist()]


def forecast_table(data, use, base="jmid"):
    """data: arrays of forecast(). use: which of the people."""
    names = list(dict.fromkeys(k.split("|")[0] for k in data if not k.startswith("facts")))
    measures = [k.split("|")[1] for k in data if k.startswith(names[0] + "|")]
    block = data["facts|block"][use]
    return {"n": int(use.sum()), "blocks": len(set(block)), "persons": len(set(data["facts|person"][use])),
            "really_meet": float(data["facts|really_meet"][use].mean()),
            "rows": {n: {m: interval(data[f"{n}|{m}"][use], block) for m in measures} for n in names},
            f"{base}_minus": {n: {m: interval(data[f"{base}|{m}"][use], block, data[f"{n}|{m}"][use]) for m in measures} for n in names if n != base}}


def drive_table(folder, facts, block_of, groups=("scene",)):
    """All drives of drive-?.pkl. facts: what tells the scenes apart. groups: means on their own for each of these."""
    rows_ = [r for f in sorted(folder.glob("drive-?.pkl")) for r in pickle.load(open(f, "rb"))]
    names = list(dict.fromkeys(r["configuration"] for r in rows_))
    judged = {n: {tuple(r[f] for f in facts): judge(r) for r in rows_ if r["configuration"] == n} for n in names}
    keys = sorted(judged[names[0]])
    block = [block_of(dict(zip(facts, k))) for k in keys]
    column = {n: {m: [judged[n][k][m] for k in keys] for m in judged[n][keys[0]]} for n in names}

    def against(base):
        return {n: {m: interval(v, block, column[base][m]) for m, v in column[n].items()} for n in names if n != base}
    with open(folder / "drives.csv", "w", newline="") as handle:
        out = csv.writer(handle)
        out.writerow(["configuration", *("route" if f == "scene" else "begin_s" if f == "begin" else f for f in facts), *column[names[0]]])
        out.writerows([n, *k, *judged[n][k].values()] for n in names for k in keys)
    return {"n": len(keys), "rows": {n: {m: interval(v, block) for m, v in column[n].items()} for n in names},
            "minus_no_AI": against("no AI"), "minus_jmid": against("jmid"), "minus_near_far": against("near_far"),
            **{"by_" + g.replace("scene", "route"): {q: {n: {m: float(np.mean([judged[n][k][m] for k in keys if k[facts.index(g)] == q])) for m in column[n]}
                                                         for n in names} for q in dict.fromkeys(k[facts.index(g)] for k in keys)} for g in groups}}


def report(folder):
    tables = {}
    for copy in ("paper", "real"):
        data = dict(np.load(folder / f"forecast-{copy}.npz"))
        for group, use in (("two or more people", data["facts|people"] > 1), ("everybody", data["facts|people"] > 0)):
            tables[f"{copy}, {group}"] = forecast_table(data, use)
    result = {"forecast": tables}
    if any(folder.glob("drive-?.pkl")):
        result["drive"] = drive_table(folder, ("scene", "begin"), lambda f: int(f["begin"] // 30))
    (folder / "results.json").write_text(json.dumps(result, indent=1))
    print("results.json", list(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["download", "forecast", "drive", "report"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("--models", type=Path, default=PKG / "model")
    parser.add_argument("--copy", nargs="+", choices=["paper", "real"], default=["paper", "real"])
    parser.add_argument("--program", type=Path)
    parser.add_argument("--shard", default="0/1")
    parser.add_argument("--domain", type=int, default=71)
    args = parser.parse_args()
    if args.command == "download":
        download(args.folder)
    elif args.command == "forecast":
        forecast(args.folder, args.models, args.copy)
    elif args.command == "drive":
        if args.program is None:
            parser.error("needs --program")
        drives(args.folder, lambda: scenes(args.folder), args.models, args.program, args.shard, args.domain)
    else:
        report(args.folder)
