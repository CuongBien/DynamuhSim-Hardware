"""Danh sách lượt cố định, chia theo người và theo buổi như chia_tap.yaml.

manifest.py create v1            tạo manifests/v1.json. Không bao giờ ghi đè
manifest.py verify v1            báo file thiếu hoặc đã đổi so với lúc tạo
manifest.py status               xem đã đủ lượt chưa, không ghi gì
"""

import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

from common import CALIBRATION, ROOT, SCENARIOS, SPLITS, bag_files, load_split, read_json, run_folders, sha256

MIN_RUNS = 10
FILES = {"run_sha256": "run.json", "reference_sha256": "reference.csv"}


def hashes(run):
    result = {key: sha256(run / name) if (run / name).is_file() else None for key, name in FILES.items()}
    return {"bag_sha256": sha256(*bag_files(run)) if bag_files(run) else None, **result}


def refusal(run, meta):
    """Why this run cannot be used, or None."""
    if meta["status"] != "recorded":
        return "lượt bị dừng giữa chừng"
    if not (run / "check.json").is_file():
        return "chưa chạy check.py"
    report = read_json(run / "check.json")
    if not report["ok"]:
        return "; ".join(report["errors"])
    if report["bag_sha256"] != sha256(*bag_files(run)):
        return "bag đã đổi sau khi kiểm tra"


def build(root):
    """Same folders, same result: nothing here depends on time or order."""
    split = load_split(root)
    runs, excluded, sessions = [], [], defaultdict(set)
    counts = {name: dict.fromkeys(SPLITS, 0) for name in SCENARIOS if name != CALIBRATION}
    for run in run_folders(root):
        meta = read_json(run / "run.json")
        if meta["scenario"] == CALIBRATION:
            continue
        if unknown := [p for p in meta["people"] if p not in split]:
            raise ValueError(f"{run.name}: {', '.join(unknown)} không có trong chia_tap.yaml")
        if reason := refusal(run, meta):
            excluded.append({"run": run.name, "reason": reason})
            continue
        mine = {split[p] for p in meta["people"]}
        sessions[meta["session"]] |= mine
        if len(mine) == 1:
            counts[meta["scenario"]][min(mine)] += 1
        runs.append({"run": run.name, "split": min(mine), "session": meta["session"], "scenario": meta["scenario"],
                     "people": meta["people"], "moving": meta["moving"], "commit": meta["code"]["commit"], **hashes(run)})
    if mixed := sorted(name for name, found in sessions.items() if len(found) > 1):
        raise ValueError(f"Buổi có người của nhiều tập, sẽ rò dữ liệu: {', '.join(mixed)}")
    incomplete = [f"{name}: {sum(row.values())} lượt, cần ít nhất {MIN_RUNS}" for name, row in counts.items()
                  if sum(row.values()) < MIN_RUNS]
    incomplete += [f"{name}: tập {', '.join(k for k in SPLITS if not row[k])} không có lượt nào"
                   for name, row in counts.items() if sum(row.values()) and not all(row.values())]
    if missing := sum(r["reference_sha256"] is None for r in runs):
        incomplete.append(f"{missing} lượt chưa có vị trí chuẩn (reference.csv)")
    return {"people": {k: sorted(p for p, v in split.items() if v == k) for k in SPLITS}, "counts": counts,
            "incomplete": incomplete, "runs": runs, "excluded": excluded}


def location(root, name):
    return Path(root) / "manifests" / f"{name}.json"


def create(root, name, allow_incomplete=False):
    path, result = location(root, name), build(root)
    if path.exists():
        raise ValueError(f"{path} đã có và không được sửa. Dùng tên mới, ví dụ v2")
    if result["incomplete"] and not allow_incomplete:
        raise ValueError("Chưa đủ dữ liệu:\n  " + "\n  ".join(result["incomplete"]) + "\nThêm --allow-incomplete để vẫn chốt")
    path.parent.mkdir(exist_ok=True)
    with open(path, "x") as handle:
        json.dump(result, handle, indent=2, ensure_ascii=False)
    path.chmod(0o444)
    return path


def verify(root, name, split=None):
    """Differences between the frozen list and the files, of one split or all. Runs recorded later are not a problem."""
    frozen, folders = read_json(location(root, name)), {r.name: r for r in run_folders(root)}
    problems = []
    for row in frozen["runs"]:
        if split and row["split"] != split:
            continue
        run = folders.get(row["run"])
        if run is None:
            problems.append(f"{row['run']}: không còn thư mục hoặc run.json")
            continue
        problems += [f"{row['run']}: {key.removesuffix('_sha256')} đã đổi" for key, value in hashes(run).items() if value != row[key]]
    if {p: k for k, people in frozen["people"].items() for p in people} != load_split(root):
        problems.append("chia_tap.yaml đã đổi")
    return problems


def show(result):
    print(f"{'tình huống':22}" + "".join(f"{s:>7}" for s in (*SPLITS, "tổng")))
    for name, row in result["counts"].items():
        print(f"{name:22}" + "".join(f"{n:7d}" for n in (*row.values(), sum(row.values()))))
    for title, rows in (("Bị loại", [f"{r['run']}: {r['reason']}" for r in result["excluded"]]), ("Còn thiếu", result["incomplete"])):
        if rows:
            print(f"{title}:\n  " + "\n  ".join(rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=["create", "verify", "status"])
    parser.add_argument("name", nargs="?", default="v1")
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--allow-incomplete", action="store_true", help="chốt dù chưa đủ lượt. Phần thiếu được ghi trong manifest")
    args = parser.parse_args()
    root = args.root.expanduser()
    try:
        if args.command == "verify":
            found = verify(root, args.name)
            print("\n".join(found) or f"{args.name}: không có gì thay đổi")
            sys.exit(bool(found))
        show(build(root))
        if args.command == "create":
            print(f"Đã chốt {create(root, args.name, args.allow_incomplete)}")
    except (ValueError, OSError) as error:
        sys.exit(f"LỖI: {error}")
