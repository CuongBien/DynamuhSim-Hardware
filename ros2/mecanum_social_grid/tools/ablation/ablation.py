"""Bảng ablation E0-E3, M0-M4, V4, V4+, NF và GST từ bag đã ghi, bằng một lệnh. Hướng dẫn: docs/DANH_GIA_ABLATION.md

ablation.py --manifest ~/dynamuhsim_data/manifests/v1.json            tập validation, dùng khi phát triển
ablation.py --manifest ... --train --passes 3                         train + validation, phát lại 3 lần bằng --clock
ablation.py --manifest ~/dynamuhsim_data/manifests/v1.json --final    tập test, chỉ chạy khi đã chốt mọi lựa chọn
ablation.py --synthetic                                               dữ liệu tổng hợp, chỉ để thử công cụ

Không chạy node nào của robot và không gửi lệnh nào. Ghi report.md, results.json, metrics.csv và scenes.csv.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time

VENV = Path(os.environ.get("DYNAMUHSIM_SOCIAL_VENV", Path.home() / ".local/share/dynamuhsim/stgcnn-venv")) / "bin/python"
if __name__ == "__main__" and VENV.is_file() and Path(sys.prefix) != VENV.parents[1]:
    os.execv(VENV, [str(VENV), *sys.argv])  # the interpreter of the robot's forecaster, with ONNX Runtime

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "dataset")]
from common import ROOT, read_json
import live
import manifest
import report
import workspace

FULL52 = {"social_profile": "full52"}
# name: (what changes, node parameters, critic lets the model overrule the straight line)
CONFIGURATIONS = {
    "E0": ("Full52, node gốc 1678a65", FULL52, False),
    "E1": ("E0 + ID và thời điểm đo thật", FULL52 | {"social_fused_ids": True, "social_warm_start": False}, False),
    "E2": ("E1 + vận tốc cho người mới", FULL52 | {"social_fused_ids": True, "social_warm_start": True}, False),
    "E3": ("E2 + giảm ảnh hưởng đường thẳng", FULL52 | {"social_fused_ids": True, "social_warm_start": True}, True),
    "M0": ("E3 với CV8", {"social_profile": "cv8", "social_fused_ids": True, "social_warm_start": True}, True),
    "M1": ("E3 với TUTR", {"social_profile": "tutr", "social_fused_ids": True, "social_warm_start": True}, True),
    "M2": ("E3 với IMM", {"social_profile": "imm", "social_fused_ids": True, "social_warm_start": True}, True),
    "M3": ("E3 với Full52 train lại", {"social_profile": "full52_robust", "social_fused_ids": True, "social_warm_start": True}, True),
    "M4": ("E3 với TUTR train lại", {"social_profile": "tutr_robust", "social_fused_ids": True, "social_warm_start": True}, True),
    # Full52 + ETH with the V4 planner, which does not read the switch of E3.
    "V4": ("Profile dual, node gốc 9a2e09c", {"social_profile": "dual"}, True),
    "V4+": ("V4 + ID, thời điểm đo thật và người mới", {"social_profile": "dual", "social_fused_ids": True, "social_warm_start": True}, True),
    "NF": ("V4+ với mạng xa train trên THÖR-MAGNI, ngưỡng gần và xa", {"social_profile": "near_far", "social_fused_ids": True, "social_warm_start": True}, True),
    "GST": ("V4+ với GST, dự báo từ 0,4 s sau khi thấy người", {"social_profile": "gst", "social_fused_ids": True, "social_warm_start": True}, True),
}
# These run the node of that commit. All others run the checked out one.
ORIGINALS = {"E0": workspace.ORIGINAL, "V4": workspace.ORIGINAL_V4}
# The critic alone differs between E2 and E3, so the node is run once for both.
NODE = {name: "E2" if name == "E3" else name for name in CONFIGURATIONS}
ROBUST = ("E3", "M1", "M2", "M3", "M4", "V4", "V4+", "NF", "GST")
NOISE_CM, LOSS_PERCENT = (0, 5, 10), (0, 10, 30)
WEIGHTS = {"full52": ["model/stgcnn.onnx"], "tutr": ["model/tutr.onnx"], "imm": ["config/imm.yaml"], "cv8": [],
           "full52_robust": ["model/stgcnn_robust.onnx"], "tutr_robust": ["model/tutr_robust.onnx"],
           "dual": ["model/stgcnn.onnx", "model/stgcnn_eth.onnx"],
           "near_far": ["model/stgcnn.onnx", "model/stgcnn_far.onnx"], "gst": ["model/stgcnn.onnx", "model/gst.onnx"]}


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--manifest", type=Path, help="file do manifest.py create tạo")
    source.add_argument("--synthetic", type=int, nargs="?", const=3, metavar="N", help="N lượt tổng hợp mỗi tình huống, mặc định 3")
    parser.add_argument("--data", type=Path, help="thư mục dữ liệu, mặc định là thư mục chứa manifests/")
    split = parser.add_mutually_exclusive_group()
    split.add_argument("--final", action="store_true", help="chấm tập test thay cho validation")
    split.add_argument("--train", action="store_true", help="chấm cả train lẫn validation")
    parser.add_argument("--passes", type=int, default=0, metavar="N",
                        help="phát lại mỗi lượt N lần theo thời gian thực qua bộ theo dõi và bộ hợp nhất của robot. 0: dùng fused đã ghi")
    parser.add_argument("--live-workers", type=int, default=2, help="số lượt phát lại cùng lúc")
    parser.add_argument("--output", type=Path, help="thư mục kết quả mới, mặc định <dữ liệu>/ablation/<manifest>_<tập>_<giờ>")
    parser.add_argument("--work", type=Path, help="giữ kết quả trung gian ở đây. Chạy lại đúng lệnh cũ thì làm tiếp từ bước còn dở")
    parser.add_argument("--backend", choices=["cpu", "tensorrt"], default="cpu", help="tensorrt chỉ có trên Jetson")
    parser.add_argument("--drive", choices=["mecanum", "diff_drive"], default="mecanum")
    parser.add_argument("--seed", type=int, default=0, help="seed của nhiễu, mất khung và bootstrap")
    parser.add_argument("--scene-every", type=float, default=2.0, help="khoảng cách giữa hai cảnh vòng kín, giây")
    parser.add_argument("--scene-seeds", type=int, default=1, help="số seed MPPI mỗi cảnh")
    parser.add_argument("--grid-delay-ms", type=float, default=20, help="trễ từ lúc phát đến lúc MPPI nhận lưới")
    parser.add_argument("--only", help="chỉ chấm các cấu hình này, ví dụ M0,V4+,GST. Mặc định là tất cả")
    parser.add_argument("--workers", type=int, default=max(1, min(8, (os.cpu_count() or 2) - 2)))
    parser.add_argument("--domain", type=int, default=60, help="ROS_DOMAIN_ID đầu tiên, dùng thêm WORKERS số tiếp theo")
    args = parser.parse_args(argv)
    if args.synthetic is not None and args.synthetic < 1 or args.workers < 1 or args.scene_seeds < 1 or args.scene_every <= 0:
        parser.error("số lượt, workers, scene-seeds và scene-every phải dương")
    if args.work and args.synthetic is not None:
        parser.error("--work chỉ dùng với --manifest")
    if args.only:
        args.only = args.only.split(",")
        if unknown := set(args.only) - set(CONFIGURATIONS):
            parser.error(f"không có cấu hình {', '.join(sorted(unknown))}")
    if args.passes < 0 or args.live_workers < 1:
        parser.error("passes không được âm, live-workers phải dương")
    if not 0 < args.domain <= 101 - max(args.workers, args.live_workers):
        parser.error("domain phải từ 1 đến 101 trừ số workers")
    return args


def choose(root, name, split):
    """Runs of one split, unchanged since the manifest was frozen. The other splits are not opened."""
    frozen = read_json(manifest.location(root, name))
    if problems := manifest.verify(root, name, split):
        raise ValueError("Dữ liệu không còn đúng với manifest:\n  " + "\n  ".join(problems))
    chosen, excluded = [], [r | {"split": None} for r in frozen["excluded"]]
    for row in frozen["runs"]:
        if row["split"] != split:
            continue
        reason = "robot di chuyển khi ghi" if row["moving"] else "chưa có vị trí chuẩn" if not row["reference_sha256"] else None
        if reason:
            excluded.append({"run": row["run"], "reason": reason, "split": split})
        else:
            chosen.append(row)
    if not chosen:
        raise ValueError(f"Manifest {name} không có lượt nào dùng được trong tập {split}")
    return frozen, chosen, excluded


def weights():
    return {profile: {"file": " + ".join(names) or None,
                      "sha256": " + ".join(hashlib.sha256((workspace.PKG / n).read_bytes()).hexdigest() for n in names) or None}
            for profile, names in WEIGHTS.items()}


class Pool:
    """Steps of replay.py in parallel, each with its own ROS domain."""

    def __init__(self, folder, setup, args):
        self.folder, self.setup, self.args, self.count = folder, setup, args, 0

    def __call__(self, tasks, workers=None):
        workers = workers or self.args.workers
        free = list(range(self.args.domain, self.args.domain + workers))

        def run(job):
            number, task = job
            domain = free.pop()
            try:
                workspace.step({"backend": self.args.backend, **task}, self.folder / f"task-{number}.json", self.setup, domain)
            finally:
                free.append(domain)
        jobs = [(self.count + i, task) for i, task in enumerate(tasks)]
        self.count += len(jobs)
        with ThreadPoolExecutor(workers) as pool:
            for _ in pool.map(run, jobs):
                pass


def resume(args):
    """The folder of --work, refused when it belongs to another command."""
    folder = args.work.expanduser().resolve()
    folder.mkdir(parents=True, exist_ok=True)
    mine = {k: str(v) for k, v in vars(args).items() if k not in ("work", "output", "manifest", "data", "domain")}
    mine["manifest"] = hashlib.sha256(args.manifest.expanduser().read_bytes()).hexdigest()
    note = folder / "command.json"
    if note.is_file() and json.loads(note.read_text()) != mine:
        raise ValueError(f"{folder} là của một lệnh khác. Chọn thư mục khác")
    note.write_text(json.dumps(mine, indent=1))
    return folder


class Stages:
    """Runs a stage unless a marker says that this folder already has its result."""

    def __init__(self, folder, tell):
        self.folder, self.tell = folder, tell

    def __call__(self, name, text, run, clean=()):
        marker = self.folder / f"{name}.done"
        if marker.is_file():
            return self.tell(f"{text}: đã có")
        self.tell(text)
        for path in clean:  # left behind by a stage that stopped halfway
            shutil.rmtree(path, ignore_errors=True)
        run()
        marker.touch()


def split_up(rows, parts):
    return [rows[i::parts] for i in range(min(parts, len(rows)))]


def make_synthetic(args, folder, setup, fusion):
    """Same seed, same data. Frozen by the real manifest tool."""
    import synthetic
    import yaml

    root = folder / "data"
    root.mkdir()
    (root / "chia_tap.yaml").write_text(yaml.safe_dump(synthetic.SPLIT))
    pool = Pool(folder, setup, args)
    pool([{"step": "synthetic", "rows": rows, "root": str(root), "seed": args.seed, "fusion": str(fusion)}
          for rows in split_up(synthetic.names(args.synthetic), args.workers)])
    return manifest.create(root, "synthetic", allow_incomplete=True)


def evaluate(args, folder):
    started = time.monotonic()
    chosen_names = args.only or list(CONFIGURATIONS)
    configurations = {n: c for n, c in CONFIGURATIONS.items() if n in chosen_names}
    robust, nodes = tuple(n for n in ROBUST if n in configurations), dict.fromkeys(NODE[n] for n in configurations)
    report.STEPS = [pair for pair in report.STEPS if set(pair) <= set(configurations)]
    report.HISTORY = tuple(n for n in report.HISTORY if n in configurations)

    def tell(text):
        print(f"[{time.monotonic() - started:5.0f} s] {text}", flush=True)
    splits = ("test",) if args.final else ("train", "val") if args.train else ("val",)
    split = "+".join(splits)
    robot = live.workspace_of(workspace.ROS2 / "dynamuhsim_perception") if args.passes else None
    code = workspace.code_state()
    scripts = {name: workspace.original_scripts(commit) for name, commit in ORIGINALS.items()}
    setup, probe, fusion = workspace.build()
    path = args.manifest.expanduser().resolve() if args.manifest else None
    if path is None:
        tell("Tạo dữ liệu TỔNG HỢP")
        path = make_synthetic(args, folder, setup, fusion)
    root = args.data.expanduser().resolve() if args.data else path.parents[1]
    if manifest.location(root, path.stem) != path:
        raise ValueError(f"{path} phải nằm trong {root / 'manifests'}")
    base = ROOT / "ablation_tong_hop" if args.synthetic else root / "ablation"
    earlier = len(list(base.glob(f"{path.stem}_test_*"))) if base.is_dir() else 0
    output = (args.output.expanduser() if args.output else base / f"{path.stem}_{split}_{time.strftime('%Y%m%d-%H%M%S')}").resolve()
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"{output} đã có kết quả. Chọn thư mục khác, công cụ không ghi đè")
    chosen, excluded = [], []
    for one in splits:
        frozen, rows, others = choose(root, path.stem, one)
        chosen += rows
        excluded += [r for r in others if r not in excluded]
    pool, prepared, stage = Pool(folder, setup, args), folder / "prepared", Stages(folder, tell)
    runs = [str(root / row["session"] / row["run"]) for row in chosen]
    grid = [(n, l) for n in NOISE_CM for l in LOSS_PERCENT]

    def prepare():
        prepared.mkdir()
        pool([{"step": "prepare", "runs": part, "out": str(prepared), "conditions": grid, "seed": args.seed, "fusion": str(fusion)}
              for part in split_up(runs, args.workers)])
    stage("prepare", f"Tập {split}: {len(chosen)} lượt. Đọc bag, chạy lại bộ hợp nhất với nhiễu và mất khung", prepare, [prepared])
    ready = passes = [str(prepared / row["run"]) for row in chosen]
    if args.passes:
        jobs = [(run, k) for k in range(1, args.passes + 1) for run in runs]
        stage("live", f"Phát lại {len(runs)} lượt × {args.passes} lần theo thời gian thực", lambda: pool([
            {"step": "live", "passes": [job], "prepared": str(prepared), "workspace": str(robot),
             "params": str(workspace.ROS2 / "dynamuhsim_perception/config/dynamic_perception.yaml")} for job in jobs], workers=args.live_workers),
            sorted(prepared.glob("*~*")))
        passes = [str(prepared / f"{Path(run).name}~{k}") for run, k in jobs]

    tasks, parts, disturbed = [], {}, [report.condition(*c) for c in grid]
    slices = {"recorded": max(1, min(args.workers, (len(passes) + 5) // 6)), "disturbed": args.workers}
    for name in nodes:
        common = {"step": "forecast", "scripts": str(scripts.get(name, workspace.PKG / "scripts")), "parameters": CONFIGURATIONS[name][1]}
        both = ["recorded", "reference"] if name in {NODE[h] for h in report.HISTORY} else ["recorded"]
        for kind, conditions, source in (("recorded", both, passes), ("disturbed", disturbed, ready)):
            if kind == "disturbed" and name not in {NODE[r] for r in robust}:
                continue
            for i, part in enumerate(split_up(source, slices[kind])):
                out = str(folder / f"{name}-{kind}-{i}.pkl")
                tasks.append(common | {"runs": part, "conditions": conditions, "out": out, "measure": False})
                parts.setdefault((name, kind), []).append(out)
    stage("forecast", "Phát lại qua node dự báo của từng cấu hình", lambda: pool(sorted(tasks, key=lambda t: -len(t["conditions"]))))

    loops = []
    for i, part in enumerate(split_up(passes, args.workers)):
        loops.append({"step": "closed_loop", "program": str(probe), "runs": part, "every_s": args.scene_every,
                      "seeds": args.scene_seeds, "drive": args.drive, "delay_ns": round(args.grid_delay_ms * 1e6),
                      "configurations": [[n, veto, params["social_profile"], parts[NODE[n], "recorded"]] for n, (_, params, veto) in configurations.items()],
                      "out": str(folder / f"loop-{i}.pkl")})
    stage("closed_loop", "Vòng kín với MPPI thật", lambda: pool(loops))

    timing = {name: folder / f"timing-{name}.pkl" for name in nodes}
    stage("timing", "Đo thời gian và bộ nhớ, từng cấu hình một", lambda: pool([
        {"step": "forecast", "scripts": str(scripts.get(name, workspace.PKG / "scripts")), "parameters": CONFIGURATIONS[name][1],
         "runs": ready[:4], "conditions": ["recorded"], "out": str(out), "measure": True} for name, out in timing.items()], workers=1))

    tell("Chấm điểm và bootstrap")
    facts = {
        # Read from the runs, so a manifest of synthetic runs given by path carries the label too.
        "synthetic": any(report.load(Path(r) / "head.pkl")["synthetic"] for r in ready),
        "origin": next((o for r in ready if (o := report.load(Path(r) / "head.pkl")["origin"])), None), "split": split, "final": args.final, "earlier_test_runs": earlier,
        "manifest": {"name": path.stem, "path": None if args.synthetic else str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                     "incomplete": frozen["incomplete"]},
        "runs": [row["run"] for row in chosen], "excluded": excluded, "code": code, "originals": {n: c for n, c in ORIGINALS.items() if n in configurations},
        "configurations": {name: {"description": text, "node_parameters": params, "model_veto": veto,
                                  "node_code": ORIGINALS.get(name, code["commit"]),
                                  **weights()[params["social_profile"]]} for name, (text, params, veto) in configurations.items()},
        "imm_config": (workspace.PKG / "config/imm.yaml").read_text(), "settings": {
            k: getattr(args, k) for k in ("backend", "drive", "seed", "scene_every", "scene_seeds", "grid_delay_ms", "passes")},
        "machine": report.machine(), "made": time.strftime("%Y-%m-%d %H:%M:%S%z")}
    report.write(output, facts, ready, passes, {n: parts[NODE[n], "recorded"] for n in configurations},
                 {n: parts[NODE[n], "disturbed"] for n in robust}, {n: timing[NODE[n]] for n in configurations},
                 [task["out"] for task in loops], robust, grid)
    tell(f"Xong: {output / 'report.md'}")
    return output


if __name__ == "__main__":
    try:
        given = arguments()
        if given.work:
            evaluate(given, resume(given))
        else:
            with tempfile.TemporaryDirectory(prefix="ablation-") as temporary:
                evaluate(given, Path(temporary))
    except (ValueError, RuntimeError, OSError) as error:
        sys.exit(f"LỖI: {error}")
