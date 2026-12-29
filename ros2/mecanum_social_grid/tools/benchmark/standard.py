"""Public pedestrian datasets in one format, complete, with the checks that decide whether they fit together. Numpy only.

    git clone https://github.com/abduallahmohamed/Social-Implicit.git   # commit 02d6a14: ETH/UCY and SDD files
    python ../ablation/thor_magni.py download                           # all 52 sessions of THÖR-MAGNI v2.0
    python standard.py Social-Implicit OUTPUT_FOLDER

One Recording is metres, N people x T steps, NaN where a person is not annotated. Steps are 0.4 s apart, 0.1 s for
THÖR-MAGNI. Nothing is sampled away: every row of every file is used.

- ETH/UCY: leave-one-out files of Social-GAN, as in the papers. A step is an annotated frame of the file, as there.
- eth_real_time: the video of the ETH scene runs too fast (SR-LSTM, CVPR 2019). Ten of its frames are 0.67 s, not 0.4 s.
  The benchmark keeps the usual 0.4 s. Whoever trains for a robot needs this version.
- SDD: files of DAG-Net in metres. Train, validation and test are later parts of the same places. Includes bicycles and cars.
- THÖR-MAGNI: motion capture. Train, validation and test are different days, so different people.
"""

import csv
from dataclasses import dataclass
import hashlib
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "ablation")]
SCENES = ("eth", "hotel", "univ", "zara1", "zara2")
TRACKS = {"eth": 181, "hotel": 1053, "univ": 24334, "zara1": 2253, "zara2": 5833}  # complete test tracks in the papers
OBSERVED, PREDICTED = 8, 12
WALKING = .3, 3.0  # m/s


@dataclass
class Recording:
    dataset: str  # eth_ucy, sdd or thor_magni
    name: str
    split: str  # of ETH/UCY: the scene left out and the part, for example eth/train
    dt: float
    xy: np.ndarray
    source: str

    @property
    def every(self):
        return round(.4 / self.dt)


def table(path, dataset, name, split):
    rows = np.loadtxt(path)[:, :4]
    frames, t = np.unique(rows[:, 0], return_inverse=True)
    people, i = np.unique(rows[:, 1], return_inverse=True)
    if len(np.unique(t * len(people) + i)) != len(rows):
        raise ValueError(f"{path}: a person twice in one frame")
    xy = np.full((len(people), len(frames), 2), np.nan, np.float32)
    xy[i, t] = rows[:, 2:]
    return Recording(dataset, name, split, .4, xy, hashlib.sha256(path.read_bytes()).hexdigest())


def real_time(r, factor=10 / 6):
    """Every person resampled from steps of 0.4 s x factor to 0.4 s."""
    steps = int((r.xy.shape[1] - 1) * factor) + 1
    at = np.arange(steps) / factor
    low = np.minimum(at.astype(int), r.xy.shape[1] - 2)
    u = (at - low)[None, :, None].astype(np.float32)
    return Recording(r.dataset, "eth_real_time", r.split, .4, r.xy[:, low] * (1 - u) + r.xy[:, low + 1] * u, r.source)


def eth_ucy(root):
    out = []
    for scene in SCENES:
        for part in ("train", "val", "test"):
            for path in sorted((root / "datasets" / scene / part).glob("*.txt")):
                name = path.stem.removesuffix(f"_{part}")
                r = table(path, "eth_ucy", name, f"{scene}/{part}")
                out += [r, real_time(r)] if name == "biwi_eth" else [r]
    return out


def sdd(root):
    return [table(path, "sdd", path.stem, part) for part in ("train", "val", "test") for path in sorted((root / "datasets/sdd" / part).glob("*.txt"))]


def thor(paths=None):
    import thor_magni

    out = []
    for split, days in thor_magni.DAYS.items():
        for path in sorted(p for d in days for p in (thor_magni.DATA / "csv").glob(f"*_{d}_*.csv")):
            xy = np.stack(list(thor_magni.read(path).values()))[:, ::10].astype(np.float32)
            out.append(Recording("thor_magni", path.stem.replace("THOR-Magni_", ""), split, .1, xy, hashlib.sha256(path.read_bytes()).hexdigest()))
    return out


def save(path, recordings):
    np.savez_compressed(path, **{f"{r.dataset}|{r.name}|{r.split}|{r.dt}|{r.source}": r.xy for r in recordings})


def load(path):
    out = []
    for key, xy in np.load(path).items():
        dataset, name, split, dt, source = key.split("|")
        out.append(Recording(dataset, name, split, float(dt), xy, source))
    return out


def scenes(r, stride=1):
    """Every 20 steps: N x 8 x 2 past and N x 12 x 2 future of those seen in the last two observed steps."""
    e, total = r.every, r.xy.shape[1]
    for start in range(0, total - 19 * e, stride):
        w = r.xy[:, start:start + 20 * e:e]
        here = np.isfinite(w[:, 6:8]).all((1, 2))
        if here.any():
            yield w[here, :8], w[here, 8:]


def kinds(past, future):
    """(complete track, seen only in part): both need the whole future to be scored."""
    ahead, seen = np.isfinite(future).all((1, 2)), np.isfinite(past).all((1, 2))
    return ahead & seen, ahead & ~seen


def audit(recordings):
    """One row per recording: does its scale and its clock look like people walking?"""
    rows = []
    for r in recordings:
        speed = np.linalg.norm(np.diff(r.xy[:, ::r.every], axis=1), axis=-1) / .4
        speed = speed[np.isfinite(speed)]
        walking = speed[(speed > WALKING[0])]
        known = np.isfinite(r.xy).all(-1)
        first, last = known.argmax(1), known.shape[1] - 1 - known[:, ::-1].argmax(1)
        holes = sum(int((~row[a:b + 1]).sum()) for row, a, b in zip(known, first, last))
        full = part = 0
        for past, future in scenes(r, r.every):
            a, b = kinds(past, future)
            full, part = full + (int(a.sum()) if a.sum() > 1 or r.dataset != "eth_ucy" else 0), part + int(b.sum())
        median = float(np.median(walking)) if len(walking) else 0.
        rows.append({"dataset": r.dataset, "recording": r.name, "split": r.split, "people": len(r.xy), "steps": r.xy.shape[1], "dt_s": r.dt,
                     "positions": int(known.sum()), "missing_inside_tracks": holes, "walking_median_mps": round(median, 2),
                     "over_3_5_mps_percent": round(100 * float((speed > 3.5).mean()), 2) if len(speed) else 0., "complete_tracks": full,
                     "partly_seen_tracks": part, "clock_ok": not len(walking) > 200 or .5 <= median <= 1.9, "sha256": r.source})
    return rows


def shared(recordings):
    """Leaks: a file in two splits of one task, or a walker at the same places in both. Whoever never moves tells nothing."""
    def walkers(part):
        out = set()
        for r in part:
            for person in r.xy:
                seen = person[np.isfinite(person).all(1)][:20]
                if len(seen) == 20 and np.ptp(seen, axis=0).max() > .5:
                    out.add(r.name.encode() + seen.tobytes())
        return out
    tasks, found = {}, []
    for r in recordings:
        if r.name != "eth_real_time":
            task, part = r.split.split("/") if "/" in r.split else (r.dataset, r.split)
            tasks.setdefault(task, {}).setdefault(part, []).append(r)
    for task, parts in tasks.items():
        for a, b in (("train", "test"), ("val", "test"), ("train", "val")):
            files = {r.source for r in parts.get(a, [])} & {r.source for r in parts.get(b, [])}
            found.append((task, a, b, len(files), len(walkers(parts.get(a, [])) & walkers(parts.get(b, [])))))
    return found


def main(root, folder):
    folder.mkdir(parents=True, exist_ok=True)
    recordings = eth_ucy(root) + sdd(root) + thor()
    rows = audit(recordings)
    with open(folder / "audit.csv", "w", newline="") as handle:
        out = csv.DictWriter(handle, rows[0])
        out.writeheader()
        out.writerows(rows)
    for dataset in ("eth_ucy", "sdd", "thor_magni"):
        for split in dict.fromkeys(r["split"] for r in rows if r["dataset"] == dataset):
            mine = [r for r in rows if (r["dataset"], r["split"]) == (dataset, split) and r["recording"] != "eth_real_time"]
            total = {k: sum(r[k] for r in mine) for k in ("people", "positions", "complete_tracks", "partly_seen_tracks")}
            print(f"{dataset:10s} {split:12s} {len(mine):3d} recordings", *(f"{k} {v:7d}" for k, v in total.items()))
    odd = [r for r in rows if not r["clock_ok"]]
    print("walking speed out of 0.5 to 1.9 m/s:", [(r["recording"], r["split"], r["walking_median_mps"]) for r in odd] or "none")
    for task, a, b, files, tracks in shared(recordings):
        if files or tracks:
            print(f"LEAK {task}: {files} files and {tracks} tracks in both {a} and {b}")
    for scene in SCENES:
        count = sum(r["complete_tracks"] for r in rows if r["split"] == f"{scene}/test" and r["recording"] != "eth_real_time")
        if count != TRACKS[scene]:
            raise SystemExit(f"{scene}: {count} complete test tracks, the papers score {TRACKS[scene]}")
    print("complete ETH/UCY test tracks equal the papers:", TRACKS)
    save(folder / "standard.npz", recordings)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(Path(sys.argv[1]), Path(sys.argv[2]))
