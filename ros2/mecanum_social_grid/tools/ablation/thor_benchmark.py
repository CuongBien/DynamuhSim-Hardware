"""THÖR-MAGNI v2.0 with the measures of eth_benchmark.py: a day of recordings that no network here learned from.

    thor_benchmark.py download FOLDER                     maps of the room (CRC-32 of the archive); trajectories: thor_magni.py download
    thor_benchmark.py forecast FOLDER [--shard k/n]       3.2 s seen, 4.8 s ahead, every session of the day not yet there
    thor_benchmark.py original FOLDER --original DIR      the published weights of the original JMID, see jmid_original.py, 2 s ahead
    thor_benchmark.py drive    FOLDER --program optimizer_probe [--shard k/n]     the robot in this room among these people
    thor_benchmark.py report   FOLDER                     results.json and drives.csv

Day: 17/05/2022, the validation day of thor_magni.py. The test day 18/05 is sealed, --open-test-day is needed to read it.
Sharded parts can run at the same time. Definitions: docs/DO_TREN_THOR_MAGNI.md.
"""

import argparse
import functools
import io
import json
from pathlib import Path
import struct
import zipfile
import zlib

import numpy as np

import eth_benchmark as bench
import thor_magni
import world

MOTIONS = ("straight", "turn", "stop", "other")
CORNER, SIZE = np.array([-9.0, -3.9]), (18.3, 7.44)  # the hall in which people walk, up to its walls, metres
MAP_ORIGIN = np.array([-8.60, -10.50])  # maps/offsets.json for May, 1 pixel = 1 cm
ROUTES = {"along, right": ((-3.5, -0.3), (4.5, -0.3)), "along, left": ((4.5, -0.3), (-3.5, -0.3)),
          "across, up": ((0.9, -2.9), (0.9, 2.6)), "across, down": ((0.9, 2.6), (0.9, -2.9))}
EVERY, APART = 60.0, 15.0


# Data

def download(folder, day):
    folder.mkdir(parents=True, exist_ok=True)
    wanted = {f"{day[:4]}_SC{s}_map.png" for s in ("1A", "1B", "2", "3")}
    for info in zipfile.ZipFile(io.BufferedReader(thor_magni.Remote(), 1 << 20)).infolist():
        name = Path(info.filename).name
        if name not in wanted or (folder / name).is_file():
            continue
        head = thor_magni.fetch(info.header_offset + 26, info.header_offset + 29)
        start = info.header_offset + 30 + sum(struct.unpack("<HH", head))
        data = zlib.decompress(thor_magni.fetch(start, start + info.compress_size - 1), -15)
        if zlib.crc32(data) != info.CRC:
            raise ValueError(f"{name}: CRC-32 differs")
        (folder / name).write_bytes(data)
    print("maps ready:", *sorted(p.name for p in folder.glob("*_map.png")))


def sessions(folder, day):
    """(name, scenario, IDs, positions P x T x 2 at 100 Hz) in order of the file names. Kept in FOLDER, the CSV files take 2 GB to read."""
    files = sorted((thor_magni.DATA / "csv").glob(f"*_{day}_*.csv"))
    if not files:
        raise ValueError("no trajectories, run thor_magni.py download")
    for path in files:
        name, kept = path.stem.split(f"{day}_")[1], folder / f"tracks-{path.stem}.npz"
        if not kept.is_file():
            tracks = thor_magni.read(path)
            np.savez(kept, ids=[int(k.split("_")[1]) for k in tracks], x=np.stack(list(tracks.values())))
        with np.load(kept) as data:
            yield name, name.split("_")[0], data["ids"].tolist(), data["x"]


def windows(number, ids, x):
    """As eth_benchmark.windows, one every 0.4 s, plus the last 0.7 s at 10 Hz and the last 1.25 s every 0.25 s.
    The start is only there to keep a session together in the intervals."""
    out, span = [], bench.SEEN + bench.AHEAD
    coarse = np.isfinite(x[:, ::40]).all(-1)
    for i in range(coarse.shape[1] - span + 1):
        now = 40 * (i + bench.SEEN - 1)
        near, quarter = x[:, now - 70:now + 1:10], x[:, now - 125:now + 1:25]
        ok = np.flatnonzero(coarse[:, i:i + span].all(1) & np.isfinite(near).all((1, 2)) & np.isfinite(quarter).all((1, 2)))
        if len(ok):
            out.append((number * bench.BLOCK_S, [ids[k] for k in ok], x[:, 40 * i:40 * (i + span):40][ok], near[ok], quarter[ok]))
    return out


def motion(x):
    """Index in MOTIONS by the speeds of the last 0.4 s seen and the last 1.6 s forecast, with the limits of metrics.motion."""
    from metrics import STILL, WALK

    before, after = (x[:, bench.SEEN - 1] - x[:, bench.SEEN - 2]) / 0.4, (x[:, -1] - x[:, -5]) / 1.6
    a, b = np.linalg.norm(before, axis=1), np.linalg.norm(after, axis=1)
    angle = np.degrees(np.arccos(np.clip((before * after).sum(1) / np.maximum(a * b, 1e-9), -1, 1)))
    return np.select([a < WALK, b < STILL, b < WALK, angle <= 15, angle >= 45], [3, 2, 3, 0, 1], 3)


def believable(p):
    """False where the recording mixed up two helmets in this window: two people within 0.2 m, or somebody faster than 3 m/s."""
    apart = np.linalg.norm(p[:, None] - p[None], axis=-1) + np.where(np.eye(len(p), dtype=bool), np.inf, 0)[..., None]
    return bool(apart.min(initial=np.inf) >= bench.CLOSE and np.linalg.norm(np.diff(p, axis=1), axis=-1).max() <= 3.0 * bench.DT)


# Forecasts

def forecast(folder, models, day, shard):
    k, n = map(int, shard.split("/"))
    names = bench.networks(models)
    for number, (session, scenario, ids, x) in enumerate(sessions(folder, day)):
        path = folder / f"forecast-{session}.npz"
        if number % n != k or path.is_file():
            continue
        found, out = windows(number, ids, x), {}
        rngs = {name: np.random.default_rng(number) for name in names}
        facts = {"block": [], "people": [], "person": [], "really_meet": [], "motion": []}
        for _, who, p, near, _ in found:
            facts["block"] += [number] * len(who)
            facts["people"] += [len(who)] * len(who)
            facts["person"] += who
            facts["really_meet"] += list(bench.meets(p[None, :, bench.SEEN:]))
            facts["motion"] += list(motion(p))
            for name, model in names.items():
                for m, v in bench.score(model(p[:, :bench.SEEN], who, rngs[name], near), p[:, bench.SEEN:]).items():
                    out.setdefault(f"{name}|{m}", []).append(np.asarray(v, float))
        np.savez_compressed(path, **{key: np.concatenate(v) for key, v in out.items()},
                            **{f"facts|{key}": np.array(v) for key, v in facts.items()}, **{"facts|scenario": np.full(len(facts["block"]), scenario)})
        print(session, len(found), "windows", flush=True)


def original(folder, models, day, authors, every, limit):
    """Every model on the same windows, one of `every`. Not the weights from simulation: on ETH they did not fit real people at all."""
    import jmid_original as goc

    found = [w for number, (_, _, ids, x) in enumerate(sessions(folder, day)) for w in windows(number, ids, x)[::every]][:limit]
    data, facts = goc.compare(found, goc.networks(models), goc.published(authors, ["original JMID, JRDB"]), 5)
    result = goc.summary(data, facts)
    goc.show("2 s ahead", result)
    (folder / "original-zeroshot.json").write_text(json.dumps(result, indent=1))


# Drives

class Room(world.World):
    """What is nearly black in the authors' map and thicker than a drawn line. The grey areas on the floor can be driven on."""

    def __init__(self, path):
        from PIL import Image
        from scipy.ndimage import binary_opening, distance_transform_edt

        super().__init__(SIZE)
        image = Image.open(path).convert("RGBA")
        ground = Image.new("RGBA", image.size, "white")
        ground.alpha_composite(image)
        row, col = np.nonzero(binary_opening(np.asarray(ground.convert("L")) < 60, np.ones((9, 9))))
        xy = np.stack([col + 0.5, image.size[1] - row - 0.5], 1) / 100 + MAP_ORIGIN - CORNER
        self.map[self.cell(xy[((xy > 0) & (xy < SIZE)).all(1)])] = True
        self.real = self.map.copy()
        self.away = distance_transform_edt(~self.real) * world.RES


room_of = functools.lru_cache(Room)  # the map has 5 million pixels


def recorded(x):
    """People at 10 Hz. Somebody unknown for more than 1 s is gone until they are seen again."""
    out = []
    for track in x[:, ::10]:
        at = np.flatnonzero(np.isfinite(track).all(-1))
        for part in np.split(at, np.flatnonzero(np.diff(at) > 10) + 1):
            if len(part) > 1:
                out.append((part * 0.1, track[part] - CORNER))
    return out


def scenes(folder, day):
    """Each route every 60 s of each session, 15 s apart. None is left out."""
    for session, scenario, _, x in sessions(folder, day):
        plan = "SC3" if scenario.startswith("SC3") else scenario  # 3A and 3B share a map
        room, tracks = room_of(folder / f"{day[:4]}_{plan}_map.png"), recorded(x)
        for i, (name, (start, goal)) in enumerate(ROUTES.items()):
            start, goal = np.array(start) - CORNER, np.array(goal) - CORNER
            for begin in np.arange(APART * i, x.shape[1] / thor_magni.RATE - bench.LIMIT, EVERY):
                people = [bench.Recorded(t - begin, xy) for t, xy in tracks if t[0] <= begin + bench.LIMIT and t[-1] >= begin]
                yield {"session": session, "begin": float(begin)}, (name, room, people, (*start, np.arctan2(*(goal - start)[::-1])), goal)


# Report

def report(folder, day):
    parts = []
    for number, (session, _, ids, x) in enumerate(sessions(folder, day)):
        parts.append(dict(np.load(folder / f"forecast-{session}.npz")))
        parts[-1]["facts|clean"] = np.concatenate([np.full(len(w[1]), believable(w[2])) for w in windows(number, ids, x)])
    data = {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}
    together = data["facts|people"] > 1
    groups = {"two or more people": together, "two or more people, clean recording": together & data["facts|clean"],
              **{f"motion, {m}": together & (data["facts|motion"] == i) for i, m in enumerate(MOTIONS)},
              **{f"scenario, {s}": together & (data["facts|scenario"] == s) for s in np.unique(data["facts|scenario"])}}
    result = {"forecast": {name: bench.forecast_table(data, use) for name, use in groups.items()}}
    if any(folder.glob("drive-?.pkl")):
        result["drive"] = bench.drive_table(folder, ("session", "scene", "begin"), lambda f: f["session"], ("scene", "session"))
    (folder / "results.json").write_text(json.dumps(result, indent=1))
    print("results.json", list(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["download", "forecast", "original", "drive", "report"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("--models", type=Path, default=bench.PKG / "model")
    parser.add_argument("--open-test-day", action="store_true")
    parser.add_argument("--original", type=Path, help="folder of jmid_original.py fetch")
    parser.add_argument("--every", type=int, default=4)
    parser.add_argument("--limit", type=int)
    parser.add_argument("--program", type=Path)
    parser.add_argument("--shard", default="0/1")
    parser.add_argument("--domain", type=int, default=71)
    args = parser.parse_args()
    recording = thor_magni.DAYS["test" if args.open_test_day else "val"][0]
    if args.command == "download":
        download(args.folder, recording)
    elif args.command == "forecast":
        forecast(args.folder, args.models, recording, args.shard)
    elif args.command == "original":
        original(args.folder, args.models, recording, args.original, args.every, args.limit)
    elif args.command == "drive":
        if args.program is None:
            parser.error("needs --program")
        bench.drives(args.folder, lambda: scenes(args.folder, recording), args.models, args.program, args.shard, args.domain)
    else:
        report(args.folder, recording)
