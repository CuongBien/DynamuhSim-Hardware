"""THÖR-MAGNI v2.0 (Zenodo 13865754, CC BY 4.0) as runs for ablation.py: people really walked, the robot and its sensors are simulated.

thor_magni.py download                     52 trajectory files by HTTP range (1 GB instead of 22), each checked by CRC-32
thor_magni.py runs --split val --root ...  segments of the days of one split as bags, reference and frozen manifest

Split by recording day, so also by person. Full52 and TUTR learned from the train days. The days are those of the original
training code, thor52/data.py in AI4Robotics at 3f68d457.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
import csv
import io
from pathlib import Path
import re
import struct
import sys
import time
import urllib.request
import zipfile
import zlib

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "dataset")]
URL = "https://zenodo.org/api/records/13865754/files/THOR_MAGNI.zip/content"
DATA = Path.home() / "social_eval/thor_magni_data"
DAYS = {"train": ("120522", "130522", "300922"), "val": ("170522",), "test": ("180522",)}
FIRST = {"val": 0, "test": 10, "train": 20}  # number before the first session of the split
PEOPLE = {"val": 10, "test": 20, "train": 30}  # and before the number of the helmet
RATE = 100
SECONDS = 13.0  # four closed-loop scenes, 2 s apart
ROOM = (-8.5, 9.0), (-3.7, 3.5)
FOV, NEAR, FAR = 1.15 / 2, .6, 6.0


# Download

class Remote(io.RawIOBase):
    """Enough of a file for zipfile to read the table of contents."""

    def __init__(self):
        self.at = 0
        with self.open(0, 0) as reply:
            if reply.status != 206:
                raise RuntimeError("Zenodo không trả lời theo range")
            self.size = int(reply.headers["Content-Range"].split("/")[1])

    @staticmethod
    def open(a, b):
        return urllib.request.urlopen(urllib.request.Request(URL, headers={"Range": f"bytes={a}-{b}", "User-Agent": "python"}), timeout=120)

    def seekable(self):
        return True

    readable = seekable

    def tell(self):
        return self.at

    def seek(self, offset, whence=0):
        self.at = offset + (0, self.at, self.size)[whence]
        return self.at

    def readinto(self, buffer):
        if self.at >= self.size:
            return 0
        with self.open(self.at, min(self.size, self.at + len(buffer)) - 1) as reply:
            data = reply.read()
        buffer[:len(data)] = data
        self.at += len(data)
        return len(data)


def fetch(a, b):
    for attempt in range(5):
        try:
            with Remote.open(a, b) as reply:
                data = reply.read()
            if len(data) == b - a + 1:
                return data
        except OSError as error:
            print("thử lại:", error, flush=True)
        time.sleep(3 * (attempt + 1))
    raise RuntimeError(f"Không tải được byte {a}-{b}")


def download(folder):
    def one(info):
        out = folder / Path(info.filename).name
        if out.is_file() and out.stat().st_size == info.file_size and zlib.crc32(out.read_bytes()) == info.CRC:
            return
        name, extra = struct.unpack("<HH", fetch(info.header_offset + 26, info.header_offset + 29))
        start, end = info.header_offset + 30 + name + extra, info.header_offset + 30 + name + extra + info.compress_size
        data = zlib.decompress(b"".join(fetch(a, min(a + (8 << 20), end) - 1) for a in range(start, end, 8 << 20)), -15)
        if len(data) != info.file_size or zlib.crc32(data) != info.CRC:
            raise RuntimeError(f"{out.name}: sai CRC-32")
        out.with_suffix(".part").write_bytes(data)
        out.with_suffix(".part").rename(out)
        print(out.name, flush=True)
    folder.mkdir(parents=True, exist_ok=True)
    files = [i for i in zipfile.ZipFile(io.BufferedReader(Remote(), 1 << 20)).infolist()
             if "/CSVs_Scenarios/" in i.filename and i.filename.endswith(".csv")]
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(one, files))
    print(f"Đủ {len(files)} file trong {folder}")


# Trajectories

def read(path):
    """{helmet: positions at 100 Hz in metres, NaN while nobody knows}. Every hole of the rigid body is bridged with the markers still seen."""
    meta = {}
    with open(path, newline="", encoding="utf-8-sig") as handle:
        lines = csv.reader(handle)
        for row in lines:
            if row[0] == "Frame":
                break
            meta[row[0]] = [c for c in row[1:] if c]
        wanted = {c: i for i, c in enumerate(row) if re.search(r"^Helmet_\d+ (- \d+ |Centroid_)[XY]$", c)}
        values = np.array([[float("nan" if line[i] in ("", "N/A") else line[i]) for i in wanted.values()] for line in lines]) / 1000
    column = dict(zip(wanted, values.T))

    def pair(name, gap=" "):
        return np.stack([column[f"{name}{gap}{axis}"] for axis in "XY"], 1)
    out = {}
    for body in (b for b in meta["BODY_NAMES"] if b.startswith("Helmet_")):
        centre = pair(f"{body} Centroid_", "")
        marks = sorted({c.rsplit(" ", 1)[0] for c in wanted if c.startswith(f"{body} - ")})
        each = np.stack([pair(k) for k in marks], 1)
        out[body] = whole(centre, each)
    return out


def whole(centre, marks):
    known = np.isfinite(marks).all(-1)
    count = known.sum(1)
    mean = np.where(known[..., None], marks, 0).sum(1) / np.maximum(count, 1)[:, None]
    mean[count == 0] = np.nan
    ok, t = np.isfinite(centre).all(-1), np.arange(len(centre))
    both = ok & np.isfinite(mean).all(-1)
    if both.sum() < 2:
        return np.full_like(centre, np.nan)
    # The distance between the two centres, carried over the hole, so neither end of it jumps.
    offset = np.stack([np.interp(t, t[both], (centre - mean)[both, k]) for k in (0, 1)], 1)
    x = np.where(ok[:, None], centre, mean + offset)
    # Nothing seen at all: a straight line for up to 0.5 s.
    at = np.flatnonzero(np.isfinite(x).all(-1))
    for a, b in zip(at, at[1:]):
        if 1 < b - a <= RATE // 2:
            u = np.arange(1, b - a)[:, None] / (b - a)
            x[a + 1:b] = x[a] * (1 - u) + x[b] * u
    good = np.isfinite(x).all(-1)
    kernel = np.ones(9)  # 0.09 s, against single jumps when a marker comes or goes
    weight = np.convolve(good, kernel, "same")
    smooth = np.stack([np.convolve(np.where(good, x[:, k], 0), kernel, "same") for k in (0, 1)], 1) / np.maximum(weight, 1)[:, None]
    smooth[~good] = np.nan
    return smooth


def turning(xy):
    """Per 0.1 s: a turn of 45 degrees or more between the last 0.4 s and 0.8 to 1.2 s ahead, as in metrics.motion."""
    p = xy[::RATE // 10]
    out = np.zeros(len(p), bool)
    a, b = (p[4:-12] - p[:-16]) / .4, (p[16:] - p[12:-4]) / .4
    na, nb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
    with np.errstate(invalid="ignore", divide="ignore"):
        out[4:-12] = (na >= .3) & (nb >= .3) & (np.degrees(np.arccos(np.clip((a * b).sum(1) / (na * nb), -1, 1))) >= 45)
    return out


def local(tracks, pose):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return (tracks - np.asarray(pose[:2])) @ np.array([[c, -s], [s, c]])


def visible(xy):
    d = np.linalg.norm(xy, axis=-1)
    with np.errstate(invalid="ignore"):
        return (d > NEAR) & (d < FAR) & (np.abs(np.arctan2(xy[..., 1], xy[..., 0])) < FOV)


def place(rng, tracks, turns):
    """Where the robot stands: of 300 poses with 3 m free ahead in the room, the one whose camera sees the most. No forecast is involved."""
    best = None
    for _ in range(300):
        pose = rng.uniform(ROOM[0][0], ROOM[0][1]), rng.uniform(ROOM[1][0], ROOM[1][1]), rng.uniform(-np.pi, np.pi)
        end = pose[0] + 3 * np.cos(pose[2]), pose[1] + 3 * np.sin(pose[2])
        if not all(lo <= v <= hi for v, (lo, hi) in zip(end, ROOM)):
            continue
        seen = visible(local(tracks[:, ::RATE // 10], pose))
        score = seen.sum() + 20 * (seen & turns).sum()
        if best is None or score > best[0]:
            best = score, pose
    return tuple(map(float, best[1]))


def kind(xy, turns):
    """Situation of the person seen longest, only to label the run."""
    seen = visible(xy[:, ::RATE // 10])
    who = int(seen.sum(1).argmax())
    path, at = xy[who, ::RATE // 10][seen[who]], turns[who] & seen[who]
    if at.any():
        k = np.flatnonzero(at)[0]
        after = xy[who, min(len(xy[who]) - 1, (k + 12) * RATE // 10)]
        return "re_vao" if abs(after[1]) < abs(xy[who, k * RATE // 10][1]) else "re_ra"
    move = path[-1] - path[0]
    if np.linalg.norm(move) < .5:
        return "dung_giua_duong"
    return "cat_ngang" if abs(move[1]) > abs(move[0]) else "doi_dau"


def segments(task):
    """Runs of one session: half at random times, half at random times with somebody turning."""
    path, split, number, count = task
    every, rng = read(Path(path)), np.random.default_rng([13865754, *Path(path).stem.encode()])
    tracks = np.stack(list(every.values()))
    turns, length, taken, rows = np.stack([turning(x) for x in tracks]), round((SECONDS + 3) * RATE), [], []
    starts = np.arange(0, tracks.shape[1] - length, RATE)
    busy = np.isfinite(tracks).all(-1)
    for i in range(count):
        wants_turn = i % 2 == 1
        for start in rng.permutation(starts):
            part = slice(start, start + length)
            if any(abs(start - s) < length for s in taken) or busy[:, part].mean(1).max() < .8:
                continue
            here = turns[:, start // 10:(start + length) // 10]
            if wants_turn and here[:, 25:-15].sum() < 5:
                continue
            taken.append(start)
            pose = place(rng, tracks[:, part], here)
            break
        else:
            continue
        xy = local(tracks[:, part], pose)
        some = np.flatnonzero(np.isfinite(xy).all(-1).any(1))
        names = [f"P{PEOPLE[split] + int(list(every)[k].split('_')[1]):02d}" for k in some]
        session = f"S{number:02d}"
        rows.append({"split": split, "session": session, "scenario": kind(xy, here), "people": names, "seconds": SECONDS,
                     "origin": "THÖR-MAGNI v2.0", "cluster": Path(path).stem, "start_s": int(start) / RATE, "robot": pose,
                     "picked_for_turn": wants_turn, "tracks": xy[some], "run": f"{session}_{'re' if wants_turn else 'ngau_nhien'}_{i + 1:02d}"})
    return rows


def build(root, split, per_session, seed, workers, reach=None):
    """Bags, reference and manifest. Never overwrites a data folder."""
    import tempfile
    import yaml
    import manifest
    import workspace

    root = root.expanduser().resolve()
    if root.exists() and any(root.iterdir()):
        raise ValueError(f"{root} đã có dữ liệu")
    files = [f for day in DAYS[split] for f in sorted((DATA / "csv").glob(f"*_{day}_*.csv"))]
    if not files:
        raise ValueError(f"Chưa có file nào trong {DATA / 'csv'}. Chạy thor_magni.py download trước")
    with ProcessPoolExecutor(min(workers, 3)) as pool:
        rows = [r for part in pool.map(segments, [(str(f), split, FIRST[split] + i + 1, per_session) for i, f in enumerate(files)]) for r in part]
    root.mkdir(parents=True, exist_ok=True)
    (root / "chia_tap.yaml").write_text(yaml.safe_dump({k: [f"P{first + n:02d}" for n in range(1, 11)] for k, first in PEOPLE.items()}))
    for row in rows:
        if reach:
            row["reach"] = reach
        path = root / f"{row['run']}.npy"
        np.save(path, row["tracks"])
        row["tracks"] = str(path)
    setup, _, fusion = workspace.build()
    with tempfile.TemporaryDirectory(prefix="thor-") as folder, ThreadPoolExecutor(workers) as pool:
        def one(k):
            workspace.step({"backend": "cpu", "step": "synthetic", "rows": rows[k::workers], "root": str(root), "seed": seed, "fusion": str(fusion)},
                           Path(folder) / f"task-{k}.json", setup, 60 + k)
        list(pool.map(one, range(min(workers, len(rows)))))
    for row in rows:
        Path(row["tracks"]).unlink()
    path = manifest.create(root, f"thor_{split}", allow_incomplete=True)
    print(f"{len(rows)} lượt từ {len(files)} phiên: {path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["download", "runs"])
    parser.add_argument("--split", choices=["train", "val", "test"], default="val")
    parser.add_argument("--root", type=Path)
    parser.add_argument("--per-session", type=int, default=4)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--reach", type=float, help="nobody is seen before they are this close in metres, as if they came out of a door")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    if args.command == "download":
        download(DATA / "csv")
    else:
        build(args.root or DATA / f"runs_{args.split}", args.split, args.per_session, args.seed, args.workers, args.reach)
