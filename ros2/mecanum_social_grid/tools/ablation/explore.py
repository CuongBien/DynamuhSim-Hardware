"""Compare critic settings on the scenes of closed_loop.py, with forecasts that replay.py already made. Offline only.

    explore.py run  OUT_PREFIX SETTINGS.json --prepared FOLDER --forecasts 'fc/train-{}-*.pkl' --program optimizer_probe [--every 2]
    explore.py show 'OUT_PREFIX-*.pkl' [--csv]

SETTINGS.json: {"name": {"forecasts": "g", ...parameters of SocialGridCritic}}. The first one is the reference.
Scenes, robot and people are the same for all of them. Eight processes, each with its own ROS domain from 61 on.
Tune on the train days only. The validation day is for settings that no longer change.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import glob
import json
import os
from pathlib import Path
import pickle
import subprocess
import sys
import tempfile

import numpy as np

PKG = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(PKG / "tools/ablation"), str(PKG / "test"), str(PKG / "scripts"), str(PKG.parent / "dynamuhsim_navigation")]
import metrics as m  # noqa: E402

SHARDS, DELAY_NS = 8, 20_000_000
OWN = {"forecasts"}


def load(path):
    with open(path, "rb") as handle:
        return pickle.load(handle)


class Probe:
    """One optimizer with one set of parameters, kept for all scenes."""

    def __init__(self, program, folder, name, extra):
        import yaml
        from check_optimizer import critic_parameters

        path = Path(folder) / f"{name}.yaml"
        critic_parameters(path, True, "predictive", 8.0, True, "/ablation/grid")
        params = yaml.safe_load(path.read_text())
        params["v3_probe"]["ros__parameters"]["FollowPath"]["SocialGridCritic"].update(extra)
        path.write_text(yaml.safe_dump(params))
        self.process = subprocess.Popen([str(program), "--scenes", "--ros-args", "--params-file", str(path), "--log-level", "fatal"],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=open(path.with_suffix(".log"), "wb"))
        self.log = path.with_suffix(".log")

    def __call__(self, name, start, grids):
        p = self.process
        p.stdin.write(f"scene {name} 0 {start} {len(grids)}\n".encode() + b"".join(b"%d\n" % len(g) + g + b"\n" for g in grids))
        p.stdin.flush()
        while (line := p.stdout.readline()) != f"SCENE {name}\n".encode():
            if not line:
                raise RuntimeError(f"optimizer_probe stopped before scene {name}, exit {p.wait(5)}: {self.log.read_text()[-600:]}")
        rows = [p.stdout.readline().split() for _ in grids]
        if p.stdout.readline() != b"END\n":
            raise RuntimeError(f"optimizer_probe stopped in scene {name}")
        numbers = np.array([row[:6] for row in rows], float)
        return numbers[:, :3], numbers[:, 3:], np.array([row[6].decode() for row in rows])

    def close(self):
        self.process.stdin.close()
        self.process.wait(20)


def shard(job):
    k, args, settings = job
    os.environ.update(ROS_DOMAIN_ID=str(61 + k), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    import closed_loop as cl

    runs = sorted(p for p in args.prepared.iterdir() if "~1" in p.name and (p / "recorded.pkl").is_file())[k::SHARDS]
    scenes = [s for r in runs for s in cl.cut(load(r / "head.pkl"), 2.0)][::args.every]
    mine, rows = {f"{s['run']}|recorded" for s in scenes}, []
    if not scenes:
        return 0
    with tempfile.TemporaryDirectory() as folder:
        start = 1_800_000_000 * m.SECOND
        probe = Probe(args.program, folder, "alone", {})
        alone = probe("alone", start, [cl.serialized(start + i * cl.STEP_NS - 10**8, []) for i in range(cl.STEPS)])[0]
        probe.close()
        groups = {}
        for i, (name, extra) in enumerate(settings.items()):
            probe = Probe(args.program, folder, i, {a: b for a, b in extra.items() if a not in OWN})
            groups.setdefault(extra["forecasts"], []).append((name, probe))
        for source, members in groups.items():
            found = {}
            for file in sorted(glob.glob(args.forecasts.format(source))):
                if any(f"{Path(r).name.split('|')[0]}|recorded" in mine for r in json.loads(Path(file).with_suffix(".json").read_text())["runs"]):
                    found.update({key: run for key, run in load(file)["runs"].items() if key in mine})
            for i, s in enumerate(scenes):
                grids = cl.arriving(s, found[f"{s['run']}|recorded"]["frames"], DELAY_NS)  # one scene in memory at a time
                for name, probe in members:
                    pose, speed, action = probe(str(i), s["start"], grids)
                    rows.append({"configuration": name, "run": s["run"], "start_s": s["start_s"], "alone": alone, "pose": pose,
                                 "speed": speed, "action": action, "people": s["people"],
                                 **m.scene_scores(alone, pose, speed, action, s["people"])})
            for _, probe in members:
                probe.close()
    with open(f"{args.out}-{k}.pkl", "wb") as handle:
        pickle.dump(rows, handle)
    return len(scenes)


NAMES = ("contact %", "<10 cm %", "missed %", "false %", "needless %", "aside cm", "loss % clear", "loss % all", "early s", "gap cm", "accel", "swaps", "harm")


def measure(r):
    """needless: moved over 15 cm or lost over 15 % of the way with nobody in it. harm: contact speed squared, robot to person."""
    pose, alone, speed, nan = r["pose"], r["alone"], r["speed"], np.nan
    gaps = np.where(np.isfinite(g := m.clearance(pose, r["people"])), g, np.inf)
    gap = gaps.min(0)
    side = np.abs(pose[:, 1] - alone[:, 1]).max()
    loss = 1 - (pose[-1, 0] - pose[0, 0]) / (alone[-1, 0] - alone[0, 0])
    away = np.linalg.norm(pose[:, :2] - alone[:, :2], axis=1) > .05
    free = np.where(np.isfinite(g := m.clearance(alone, r["people"])), g, np.inf).min(0)
    end, conflict, clear = int(np.argmin(free)), r["conflict"], r["clear"]
    sideways = speed[np.abs(speed[:, 1]) > .05, 1]
    relative = np.diff(r["people"] - pose[None, :, :2], axis=1) / .05
    touching = gaps[:, 1:] < 0
    harm = (np.where(touching, (relative**2).sum(-1), 0).max() / 1.96) if touching.any() else 0.
    return [100 * r["collided"], 100 * (gap < .10).any() if conflict else nan, 100 * r["missed"] if conflict else nan,
            100 * r["false_yield"] if clear else nan, 100 * (side > .15 or loss > .15) if clear else nan, 100 * side if clear else nan,
            100 * loss if clear else nan, 100 * loss, (end - int(np.argmax(away))) * .05 if conflict and away[:end].any() else 0. if conflict else nan,
            100 * min(gap.min(), 2) if conflict else nan, np.sqrt(((np.diff(speed[:, :2], axis=0) / .05)**2).sum(1).mean()),
            np.sum(np.diff(np.sign(sideways)) != 0), min(harm, 4.)]


def show(pattern):
    found = {}
    for file in sorted(glob.glob(pattern)):
        for r in load(file):
            found.setdefault(r["configuration"], {})[r["run"], r["start_s"]] = r
    keys = sorted(set.intersection(*map(set, found.values())))
    session = np.array([k[0][:3] for k in keys])
    names, rng = np.unique(session), np.random.default_rng(0)
    draws = [np.concatenate([np.flatnonzero(session == s) for s in rng.choice(names, len(names))]) for _ in range(1000)]
    values = {c: np.array([measure(d[k]) for k in keys], float) for c, d in found.items()}
    base = next(iter(values.values()))
    print("scenes", len(keys), "conflict", int(np.isfinite(base[:, 1]).sum()), "clear", int(np.isfinite(base[:, 3]).sum()), "sessions", len(names))
    print(" " * 30 + " ".join(f"{n:>17s}" for n in NAMES))
    for c, x in values.items():
        line = f"{c:30s}"
        for i in range(len(NAMES)):
            cell = f"{np.nanmean(x[:, i]):.2f}" if i == 12 else f"{np.nanmean(x[:, i]):.1f}"
            if x is not base and i in (0, 1, 4, 7, 9, 12):
                low, high = np.percentile([np.nanmean(x[d, i]) - np.nanmean(base[d, i]) for d in draws], [2.5, 97.5])
                cell += f"({low:+.2f};{high:+.2f})" if i == 12 else f"({low:+.0f};{high:+.0f})"
            line += f" {cell:>17s}"
        print(line)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["run", "show"])
    parser.add_argument("out")
    parser.add_argument("settings", type=Path, nargs="?")
    parser.add_argument("--prepared", type=Path)
    parser.add_argument("--forecasts")
    parser.add_argument("--program", type=Path)
    parser.add_argument("--every", type=int, default=1)
    args = parser.parse_args()
    if args.command == "show":
        show(args.out)
    else:
        with ProcessPoolExecutor(SHARDS) as pool:
            jobs = [(k, args, json.loads(args.settings.read_text())) for k in range(SHARDS)]
            print("scenes", sum(pool.map(shard, jobs)))
        show(f"{args.out}-*.pkl")
