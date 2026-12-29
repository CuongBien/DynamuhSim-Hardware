"""Scores of all configurations on the same windows, and the files the evaluation leaves behind."""

import csv
import json
import os
from pathlib import Path
import pickle
import platform

import numpy as np

import metrics as m

GROUPS = {"all": "Tất cả", "straight": "Đi thẳng", "turn": "Rẽ ≥ 45°", "stop": "Dừng", "new": "Người mới"}
HORIZONS = {"0.4": 3, "0.8": 7, "1.2": 11}
STEPS = (("E1", "E0"), ("E2", "E1"), ("E3", "E2"), ("M0", "E3"), ("M1", "E3"), ("M2", "E3"),
         ("M3", "E3"), ("M4", "M1"), ("M3", "M4"),
         ("V4+", "V4"), ("V4+", "E3"),
         ("NF", "V4+"), ("GST", "V4+"), ("GST", "NF"), ("GST", "M0"))
REPEATS = 2000
HISTORY = ("E3", "M1", "M3", "M4", "GST")  # The networks for 1.2 s, also with the history of the reference
SPLITS = {"val": "validation", "train+val": "train + validation", "test": "TEST"}


def load(path):
    with open(path, "rb") as handle:
        return pickle.load(handle)


def condition(noise_cm, loss_percent):
    return f"{noise_cm}cm-{loss_percent}%"


def machine():
    try:
        name = Path("/proc/device-tree/model").read_text().strip("\0\n ")
    except OSError:
        name = platform.machine()
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                name = f"{line.split(':', 1)[1].strip()} ({name})"
                break
    return {"name": name, "jetson": "Jetson" in name, "cpus": os.cpu_count()}


class Table:
    """Long-format results: one row per measure, with its interval and how much data is behind it."""

    def __init__(self, runs, seed):
        self.boot, self.rows = m.Bootstrap(runs, REPEATS, seed), []

    def add(self, table, configuration, measure, values, run, unit, quantile=None, **where):
        return self.row(table, configuration, measure, self.boot(values, run, quantile), unit, **where)

    def row(self, table, configuration, measure, result, unit, **where):
        value, low, high, n, runs = result
        row = {"table": table, "configuration": configuration, "condition": "recorded", "group": "all", "windows": "-", **where,
               "measure": measure, "unit": unit, "value": value, "low": low, "high": high, "n": n, "runs": runs}
        self.rows.append(row)
        return row

    def find(self, **wanted):
        return next((r for r in self.rows if all(r[k] == v for k, v in wanted.items())), None)


# Scores

def windows(heads):
    out = []
    for head in heads:
        times = m.anchors([f.stamp for f in head["sightings"]], head["started"], head["ended"])
        people = {name: m.Reference(*rows) for name, rows in head["reference"].items()}
        out.append(m.Run(head["run"], people, times).look(head["sightings"]))
    return out


def flat(runs, values):
    """People x windows of every run in one row."""
    return np.concatenate([np.reshape(v, (r.usable.size, *np.shape(v)[2:])) for r, v in zip(runs, values)])


def scored(paths, runs):
    """Scores of every run in these files. One file is open at a time: all raw forecasts together would not fit in a Jetson."""
    runs, out = {r.name: r for r in runs}, {}
    for path in paths:
        for key, found in load(path)["runs"].items():
            out[key] = (m.score(runs[key.split("|")[0]], [m.Frame(f["stamp"], f["people"]) for f in found["frames"]]),
                        {k: found[k] for k in ("rejected", "due", "dropped")})
    return out


def score_condition(table, runs, cluster, results, name, tables):
    """All configurations in results on one condition, on windows they share. cluster: the recorded run behind each of runs."""
    scores = {c: [found[f"{r.name}|{name}"][0] for r in runs] for c, found in results.items()}
    valid, run = flat(runs, [r.usable & r.seen for r in runs]), np.repeat(cluster, [r.usable.size for r in runs])
    group = flat(runs, [r.group for r in runs])
    new = flat(runs, [(r.since >= 0) & (r.since <= m.NEW_NS) for r in runs])
    status = {c: flat(runs, [s.status for s in rows]) for c, rows in scores.items()}
    error = {c: 100 * flat(runs, [s.error for s in rows]) for c, rows in scores.items()}
    common = valid & np.all([v >= m.VELOCITY for v in status.values()], axis=0)
    full = valid & np.all([v >= m.HOLD for v in status.values()], axis=0)
    member = {"all": np.ones(len(valid), bool), "new": new, **{g: group == g for g in ("straight", "turn", "stop")}}
    where = {"condition": name}
    for c in results:
        for label, chosen in (("common", common), ("full", full)):
            for g, inside in member.items():
                rows, at = error[c][chosen & inside], run[chosen & inside]
                place = {**where, "group": g, "windows": label}
                table.add(tables[0], c, "ADE", rows.mean(1), at, "cm", **place)
                for seconds, k in HORIZONS.items():
                    table.add(tables[0], c, f"FDE@{seconds}", rows[:, k], at, "cm", **place)
                table.add(tables[0], c, "P90 FDE@1.2", rows[:, 11], at, "cm", 90, **place)
        for measure, missing in (("no forecast", status[c] < m.VELOCITY), ("held", status[c] == m.HOLD), ("absent", status[c] == m.MISSING)):
            table.add(tables[1], c, measure, 100 * missing[valid], run[valid], "%", **where)
        table.add(tables[1], c, "ID switches", [m.id_switches(s) for s in scores[c]], cluster, "per run", **where)
        counted = [results[c][f"{r.name}|{name}"][1] for r in runs]
        table.add(tables[1], c, "dropped frames", [100 * n["dropped"] / max(1, n["due"]) for n in counted], cluster, "%", **where)
    return scores, {"common": common, "new": full & new}, error, run, {"usable": int(sum(r.usable.sum() for r in runs)), "seen": int(valid.sum()), "common": int(common.sum()),
                                        "full": int(full.sum()), **{g: int((valid & inside).sum()) for g, inside in member.items() if g != "all"}}


def repeats(table, heads, scores, chosen, error, run, group, scenes, order):
    """The same measures for each pass alone. How far they lie apart is what a difference between models has to exceed."""
    number = np.repeat([h["pass"] for h in heads], [s.status.size for s in next(iter(scores.values()))])
    for k in sorted({h["pass"] for h in heads}):
        where = {"condition": f"pass {k}"}
        for c in error:
            for g in ("all", "straight", "turn"):
                inside = chosen["common"] & (number == k) & ((group == g) | (g == "all"))
                table.add("repeat", c, "ADE", error[c][inside].mean(1), run[inside], "cm", group=g, windows="common", **where)
                table.add("repeat", c, "FDE@1.2", error[c][inside][:, 11], run[inside], "cm", group=g, windows="common", **where)
        for c in dict.fromkeys(r["configuration"] for r in scenes):
            rows = [r for r in scenes if r["configuration"] == c and r["run"].endswith(f"~{k}")]
            for measure, key, which in (("missed conflicts", "missed", "conflict"), ("false yields", "false_yield", "clear")):
                rows_in = [r for r in rows if r[which]]
                table.add("repeat", c, measure, [100.0 * r[key] for r in rows_in], [order[r["run"]] for r in rows_in], "%", **where)


def spread(table, configuration, measure, group="all"):
    """Highest minus lowest pass, None with fewer than two passes."""
    found = [r["value"] for r in table.rows if r["table"] == "repeat" and r["configuration"] == configuration
             and r["measure"] == measure and r["group"] == group and r["value"] is not None]
    return max(found) - min(found) if len(found) > 1 else None


def exact_history(table, runs, cluster, results):
    """Full52 and TUTR once more, with the history of the reference instead of the fused one, on the same windows."""
    both = {(c, source): [results[c][f"{r.name}|{source}"][0] for r in runs] for c in HISTORY for source in ("recorded", "reference")}
    group, run = flat(runs, [r.group for r in runs]), np.repeat(cluster, [r.usable.size for r in runs])
    common = flat(runs, [r.usable & r.seen for r in runs])
    common &= np.all([flat(runs, [s.status for s in rows]) == m.MODEL for rows in both.values()], axis=0)
    error = {key: 100 * flat(runs, [s.error for s in rows]) for key, rows in both.items()}
    for g in ("all", "straight", "turn", "stop"):
        inside = common & ((group == g) | (g == "all"))
        for (c, source), e in error.items():
            table.add("history", c, "ADE", e[inside].mean(1), run[inside], "cm", condition=source, group=g, windows="history")
            table.add("history", c, "FDE@1.2", e[inside][:, 11], run[inside], "cm", condition=source, group=g, windows="history")
        for c in HISTORY:
            fused, exact = (error[c, source][inside][:, 11] for source in ("recorded", "reference"))
            table.row("history", c, "FDE@1.2 gain", table.boot.gain(exact, fused, run[inside]), "%", condition="reference", group=g, windows="history")
    return int(common.sum())


def continuity(table, runs, cluster, scores, common):
    """Waiting time and jumps. They need the order of the windows."""
    edges = np.cumsum([0] + [r.usable.size for r in runs])
    for c, rows in scores.items():
        waits = [(cluster[i], w) for i, (r, s) in enumerate(zip(runs, rows)) for w in m.waits(r, s)]
        for k, measure in enumerate(("first forecast", "full history")):
            came = [(i, w[k]) for i, w in waits if w[k] is not None]
            table.add("tracking", c, measure, [w for _, w in came], [i for i, _ in came], "s")
            table.add("tracking", c, f"{measure} never", [100 * (w[k] is None) for _, w in waits], [i for i, _ in waits], "%")
        jumps = [(cluster[i], 100 * j) for i, (r, s) in enumerate(zip(runs, rows))
                 for j in m.jumps(r, s, common[edges[i]:edges[i + 1]].reshape(r.usable.shape))]
        table.add("tracking", c, "jump", [j for _, j in jumps], [i for i, _ in jumps], "cm")
        table.add("tracking", c, "jump P95", [j for _, j in jumps], [i for i, _ in jumps], "cm", 95)


def timing(table, measured, order):
    for c, path in measured.items():
        found = load(path)
        frames = [(order[key.split("|")[0]], f) for key, run in found["runs"].items() for f in run["frames"]]
        for measure, key in (("inference", "infer_ms"), ("node", "compute_ms"), ("grid age", "age_ms")):
            rows = [(i, f[key]) for i, f in frames if f[key] is not None]
            for q in (50, 95):
                table.add("runtime", c, f"{measure} P{q}", [v for _, v in rows], [i for i, _ in rows], "ms", q)
        for measure, key in (("peak RSS", "peak_mib"), ("model load", "loaded_mib")):
            table.rows.append({"table": "runtime", "configuration": c, "condition": "recorded", "group": "all", "windows": "-",
                               "measure": measure, "unit": "MiB", "value": found[key], "low": None, "high": None, "n": 1, "runs": 0})


def scene_counts(scenes):
    """Scenes of one configuration. All have the same ones, and --only may leave out any of them."""
    one = [r for r in scenes if r["configuration"] == scenes[0]["configuration"]]
    return {"all": len(one), "conflict": sum(r["conflict"] for r in one), "clear": sum(r["clear"] for r in one)}


def closed_loop(table, scenes, order):
    for c in dict.fromkeys(row["configuration"] for row in scenes):
        rows = [r for r in scenes if r["configuration"] == c]

        def add(measure, key, unit, which=lambda r: True, scale=1, quantile=None):
            chosen = [r for r in rows if which(r) and r[key] is not None]
            table.add("closed_loop", c, measure, [scale * float(r[key]) for r in chosen], [order[r["run"]] for r in chosen], unit, quantile)

        def conflict(r):
            return r["conflict"]
        add("min gap", "min_gap_m", "cm", conflict, 100)
        add("min gap P10", "min_gap_m", "cm", conflict, 100, 10)
        add("collisions", "collided", "%", scale=100)
        add("missed conflicts", "missed", "%", conflict, 100)
        add("lead time", "lead_s", "s", conflict)
        add("false yields", "false_yield", "%", lambda r: r["clear"], 100)
        add("jerk", "jerk_mps3", "m/s3")
        add("stops", "stops", "per scene")
        add("travel", "travel_m", "m")


def fidelity(heads):
    """The fusion run again on undisturbed sensors, against what the robot recorded."""
    people = sum(h["repeat"]["people"] for h in heads)
    return {"people": people, "missing_percent": 100 * sum(h["repeat"]["missing"] for h in heads) / max(1, people),
            "worst_p95_cm": 100 * max((h["repeat"]["p95_m"] or 0 for h in heads), default=0)}


def live_loss(heads):
    """Sensor messages the robot's own nodes gave no output for, over all passes."""
    live = [h["live"] for h in heads if h.get("live")]
    if not live:
        return None
    scans, camera, tracked, fused = (sum(row[k] for row in live) for k in ("scan", "camera", "tracked", "fused"))
    return {"scans": scans, "camera": camera, "tracker_lost_percent": 100 * (1 - tracked / scans),
            "fusion_lost_percent": 100 * (1 - fused / max(1, tracked + camera))}


def write(output, facts, ready, passes, forecasts, disturbed, measured, loops, robust, grid):
    """ready: the recorded runs, for the disturbances. passes: what the main tables use, the live passes or ready itself."""
    base = [load(Path(folder) / "head.pkl") for folder in ready]
    heads = base if passes == ready else [load(Path(folder) / "head.pkl") for folder in passes]
    # Segments of one recording share their people, so they are drawn together.
    clusters = {c: i for i, c in enumerate(dict.fromkeys(h["cluster"] for h in base))}
    number = {h["run"]: clusters[h["cluster"]] for h in base}
    order = {h["run"]: number[h["source"]] for h in [*base, *heads]}
    cluster, every = (np.array([order[h["run"]] for h in rows]) for rows in (heads, base))
    runs, whole, table = windows(heads), windows(base), Table(len(clusters), facts["settings"]["seed"])
    cache = {}

    def results_of(forecasts, runs):
        for paths in forecasts.values():
            if tuple(paths) not in cache:
                cache[tuple(paths)] = scored(paths, runs)
        return {c: cache[tuple(paths)] for c, paths in forecasts.items()}
    results = results_of(forecasts, runs)
    scores, chosen, error, run, counts = score_condition(table, runs, cluster, results, "recorded", ("forecast", "tracking"))
    for a, b in STEPS:
        for measure, values in (("ADE", error[a].mean(1) - error[b].mean(1)), ("FDE@1.2", error[a][:, 11] - error[b][:, 11])):
            table.add("difference", f"{a} - {b}", measure, values[chosen["common"]], run[chosen["common"]], "cm", windows="common")
            table.add("difference", f"{a} - {b}", measure, values[chosen["new"]], run[chosen["new"]], "cm", group="new", windows="full")
    continuity(table, runs, cluster, scores, chosen["common"])
    exact = exact_history(table, runs, cluster, results)
    timing(table, measured, order)
    scenes = [row for path in loops for row in load(path)]
    closed_loop(table, [r for r in scenes if r["configuration"] != "alone"], order)
    alone = [r for r in scenes if r["configuration"] == "alone"]
    scenes = [r for r in scenes if r["configuration"] != "alone"]
    if passes != ready:
        repeats(table, heads, scores, chosen, error, run, flat(runs, [r.group for r in runs]), scenes, order)
    counts = {"recorded": counts, "history": exact}
    others = results_of(disturbed, whole)
    for c in grid:
        *_, counts[condition(*c)] = score_condition(table, whole, every, {r: others[r] for r in robust}, condition(*c), ("robustness", "robustness"))
    facts |= {"windows": counts, "scenes": {**scene_counts(scenes),
                         "alone_jerk_mps3": float(np.mean([r["jerk_mps3"] for r in alone])) if alone else None,
                         "alone_travel_m": float(np.mean([r["travel_m"] for r in alone])) if alone else None},
              "fusion_repeat": fidelity(base), "live": live_loss(heads), "bootstrap_repeats": REPEATS, "definitions": m.DEFINITIONS,
              "rejected_messages": {c: sum(results[c][f"{r.name}|recorded"][1]["rejected"] for r in runs) for c in results}}

    output.mkdir(parents=True, exist_ok=True)
    label = "TONG_HOP" if facts["synthetic"] else "THOR_MAGNI_CAM_BIEN_MO_PHONG" if facts["origin"] else "BAG_THAT"
    with open(output / "metrics.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, ["data", "split", *table.rows[0]])
        writer.writeheader()
        writer.writerows({"data": label, "split": facts["split"], **r} for r in table.rows)
    with open(output / "scenes.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, ["data", "split", *(scenes[0] if scenes else ["configuration"])])
        writer.writeheader()
        writer.writerows({"data": label, "split": facts["split"], **r} for r in scenes)
    (output / "results.json").write_text(json.dumps({**facts, "metrics": table.rows}, indent=1, ensure_ascii=False, allow_nan=False) + "\n")
    (output / "report.md").write_text(markdown(facts, table, robust, grid))


# Report

def number(value, digits=1):
    return "-" if value is None else f"{value:.{digits}f}".replace(".", ",")


def cell(row, digits=1):
    if row is None or row["value"] is None:
        return "-"
    text = number(row["value"], digits)
    return text if row["low"] is None else f"{text} [{number(row['low'], digits)}; {number(row['high'], digits)}]"


def grid_of(header, rows):
    return "\n".join(["| " + " | ".join(header) + " |", "|" + "---|" * len(header), *("| " + " | ".join(map(str, r)) + " |" for r in rows), ""])


def markdown(facts, table, robust, grid):
    names, find = list(facts["configurations"]), table.find
    split, passes = SPLITS[facts["split"]], facts["settings"]["passes"]
    code, counts, scenes = facts["code"], facts["windows"]["recorded"], facts["scenes"]
    out = ["# Ablation dự báo người đi bộ" + (" (DỮ LIỆU TỔNG HỢP)" if facts["synthetic"] else ""), ""]
    if facts["synthetic"]:
        out += ["> **DỮ LIỆU TỔNG HỢP.** Người, LiDAR và camera đều do chương trình sinh ra để thử công cụ. "
                "Không dùng các số này để chọn model hay đưa vào báo cáo kết quả.", ""]
    if facts["origin"]:
        out += [f"> **{facts['origin']}, cảm biến mô phỏng.** Quỹ đạo là của người thật, đo bằng motion capture. Vị trí robot, LiDAR và camera do chương trình "
                "sinh ra theo đặc tính của robot. Khoảng tin cậy lấy lại mẫu theo phiên ghi, vì các đoạn cùng phiên có chung người.", ""]
    out += [f"- Tập: **{split}**, {len(facts['runs'])} lượt, manifest `{facts['manifest']['name']}` (SHA-256 `{facts['manifest']['sha256'][:16]}…`)"]
    if facts["final"]:
        out += [f"- Trước lần này, thư mục kết quả đã có {facts['earlier_test_runs']} lần chấm tập test. Tập test chỉ nên chấm một lần."]
    out += [f"- Code: nhánh `{code['branch']}`, commit `{code['commit'][:12]}`; "
            + ", ".join(f"{n} chạy node của `{commit}`" for n, commit in facts["originals"].items()),
            f"- Máy: {facts['machine']['name']}, {'Jetson' if facts['machine']['jetson'] else '**không phải Jetson**'}, backend `{facts['settings']['backend']}`",
            f"- Đầu vào của các bảng chính: " + (f"**{passes} lần phát lại** mỗi lượt qua bộ theo dõi LiDAR và bộ hợp nhất thật, `ros2 bag play --clock`" if passes
                                                 else "`/perception/fused_objects` đã ghi trong bag, chỉ một lần"),
            f"- Tạo lúc {facts['made']}", ""]
    if code["changed"]:
        out += [f"> Code có {len(code['changed'])} file khác commit trên (chưa commit), danh sách trong `results.json`. Muốn lặp lại đúng kết quả thì cần commit trước.", ""]
    out += ["Ngoặc vuông là khoảng tin cậy 95%, bootstrap theo lượt chạy. Dấu `-` nghĩa là không có dữ liệu hoặc chỉ có một lượt. "
            "Mọi định nghĩa nằm ở cuối báo cáo.", ""]

    out += ["## Cấu hình", "", grid_of(["Cấu hình", "Nội dung", "Model", "SHA-256"], [
        [n, c["description"], c["file"] or "không có trọng số", f"`{c['sha256']}`" if c["sha256"] else "-"]
        for n, c in facts["configurations"].items()])]
    out += [f"E2 và E3 dùng chung dự báo vì chỉ khác nhau trong bộ chấm điểm MPPI. Khác biệt của chúng chỉ có thể thấy ở phần vòng kín.", "",
            "V4, V4+, NF và GST dùng bộ né V4, các cấu hình khác dùng bộ né V3. Trong 1,2 s đầu, V4 và V4+ lấy đúng đường của Full52 nên sai số ở đây "
            "bằng cấu hình Full52 có cùng dữ liệu vào (E0 và E3). NF cũng vậy. GST chỉ khác ở người mới thấy từ 0,4 đến 0,7 s, vì nó dự báo họ bằng mạng sớm hơn. "
            "Báo cáo không chấm dự báo từ 1,2 đến 4,8 s, far_horizon.py làm việc đó.", ""]

    out += ["## Sai số trên tập chung", "",
            f"{counts['usable']} cửa sổ có vị trí chuẩn, bộ hợp nhất thấy người trong {counts['seen']}. "
            f"Mọi cấu hình đều có dự báo trong {counts['common']} cửa sổ, bảng này chỉ tính trên đó. Đơn vị cm.", "",
            grid_of(["", "ADE", "FDE 0,4 s", "FDE 0,8 s", "FDE 1,2 s", "P90 FDE 1,2 s"], [
                [n, *(cell(find(table="forecast", configuration=n, condition="recorded", group="all", windows="common", measure=q))
                      for q in ("ADE", "FDE@0.4", "FDE@0.8", "FDE@1.2", "P90 FDE@1.2"))] for n in names])]
    out += ["### Chênh lệch theo cặp", "", "Âm nghĩa là cấu hình đứng trước có sai số nhỏ hơn. Khoảng tin cậy chứa 0 thì chưa kết luận được. "
            "Tập chung không chứa người chưa đủ lịch sử, nên tác dụng của E2 chỉ hiện ở hai cột người mới.", "",
            grid_of(["", "ADE (cm)", "FDE 1,2 s (cm)", "ADE người mới (cm)", "FDE 1,2 s người mới (cm)"],
                    [[f"{a} − {b}", *(cell(find(table="difference", configuration=f"{a} - {b}", group=g, measure=q), 2)
                                      for g in ("all", "new") for q in ("ADE", "FDE@1.2"))] for a, b in STEPS])]
    out += ["### Theo chuyển động", "",
            "Người mới tính trên tập đủ: cấu hình không có dự báo được chấm như người đứng yên. Các nhóm khác tính trên tập chung.", ""]
    for measure, title in (("ADE", "ADE (cm)"), ("FDE@1.2", "FDE 1,2 s (cm)"), ("P90 FDE@1.2", "P90 FDE 1,2 s (cm)")):
        def row_of(n, g):
            return find(table="forecast", configuration=n, condition="recorded", group=g, windows="full" if g == "new" else "common", measure=measure)
        chosen = [g for g in GROUPS if g != "all"]
        out += [grid_of([title, *(f"{GROUPS[g]} ({row_of(names[0], g)['n']} cửa sổ, {row_of(names[0], g)['runs']} lượt)" for g in chosen)],
                        [[n, *(cell(row_of(n, g)) for g in chosen)] for n in names])]

    def track(n, q, digits=1):
        return cell(find(table="tracking", configuration=n, condition="recorded", measure=q), digits)
    out += ["## Không có dự báo", "", f"Trên {counts['seen']} cửa sổ bộ hợp nhất thấy người.", "",
            grid_of(["", "Tổng (%)", "Chưa đủ lịch sử, giữ đứng yên (%)", "Không có người trong đầu ra (%)", "Tin bị node từ chối"],
                    [[n, track(n, "no forecast"), track(n, "held"), track(n, "absent"), facts["rejected_messages"][n]] for n in names])]
    out += ["## Theo dõi và độ ổn định", "",
            grid_of(["", "Đổi ID mỗi lượt", "Chờ dự báo đầu tiên (s)", "Không kịp có dự báo (%)", "Chờ đủ lịch sử (s)", "Không kịp đủ lịch sử (%)",
                     "Độ nhảy (cm)", "Độ nhảy P95 (cm)", "Khung bị rớt (%)"],
                    [[n, track(n, "ID switches", 2), track(n, "first forecast", 2), track(n, "first forecast never"), track(n, "full history", 2),
                      track(n, "full history never"), track(n, "jump"), track(n, "jump P95"), track(n, "dropped frames", 2)] for n in names])]
    if facts["live"]:
        out += [f"Khi phát lại, bộ theo dõi LiDAR không trả lời {number(facts['live']['tracker_lost_percent'], 2)}% trong {facts['live']['scans']} vòng quét, "
                f"bộ hợp nhất không trả lời {number(facts['live']['fusion_lost_percent'], 2)}% tin nhận từ hai cảm biến.", ""]

    def exact(n, source, g, q="FDE@1.2", digits=1):
        return cell(find(table="history", configuration=n, condition=source, group=g, measure=q), digits)
    out += ["## Với lịch sử từ vị trí chuẩn", "", "Tách lỗi của cảm biến, bộ theo dõi và bộ hợp nhất khỏi lỗi của model. "
            f"Cùng {facts['windows']['history']} cửa sổ cho mọi ô. Cột giảm dương nghĩa là lịch sử chuẩn cho sai số nhỏ hơn.", "",
            grid_of(["FDE 1,2 s", *(f"{GROUPS[g]}: {t}" for g in ("all", "straight", "turn") for t in ("hợp nhất (cm)", "chuẩn (cm)", "giảm (%)"))],
                    [[n, *(x for g in ("all", "straight", "turn") for x in (exact(n, "recorded", g), exact(n, "reference", g),
                                                                            exact(n, "reference", g, "FDE@1.2 gain")))] for n in HISTORY])]
    if passes > 1:
        out += [f"## Dao động giữa {passes} lần phát lại", "", "Hiệu giữa lần cao nhất và lần thấp nhất của cùng một cấu hình. Chênh lệch giữa hai model nhỏ hơn "
                "mức này thì không kết luận được.", "",
                grid_of(["", "FDE 1,2 s (cm)", "FDE đi thẳng (cm)", "FDE khi rẽ (cm)", "Bỏ sót xung đột (điểm %)", "Nhường nhầm (điểm %)"],
                        [[n, *(number(spread(table, n, "FDE@1.2", g), 2) for g in ("all", "straight", "turn")),
                          *(number(spread(table, n, q), 1) for q in ("missed conflicts", "false yields"))] for n in names])]

    def run_time(n, q, digits=1):
        row = find(table="runtime", configuration=n, measure=q)
        return number(row and row["value"], digits)
    out += ["## Thời gian và bộ nhớ", "",
            "" if facts["machine"]["jetson"] else "> Đo trên máy này, **không phải Jetson**. Chỉ dùng để so sánh thô giữa các model.", "",
            grid_of(["", "Suy luận P50 (ms)", "Suy luận P95 (ms)", "Node P50 (ms)", "Node P95 (ms)", "Tuổi lưới P50 (ms)", "Tuổi lưới P95 (ms)",
                     "RAM cao nhất (MiB)", "Nạp model (MiB)"],
                    [[n, run_time(n, "inference P50", 2), run_time(n, "inference P95", 2), run_time(n, "node P50", 2), run_time(n, "node P95", 2),
                      run_time(n, "grid age P50", 0), run_time(n, "grid age P95", 0), run_time(n, "peak RSS", 0), run_time(n, "model load", 0)] for n in names])]

    def loop(n, q, digits=1):
        return cell(find(table="closed_loop", configuration=n, measure=q), digits)
    out += ["## Vòng kín", "", f"{scenes['all']} cảnh mỗi cấu hình, {scenes['conflict']} cảnh có xung đột thật, {scenes['clear']} cảnh không có. "
            f"Kiểu lái `{facts['settings']['drive']}`. Khi không có ai, robot ảo có độ giật {number(scenes['alone_jerk_mps3'])} m/s³ và đi "
            f"{number(scenes['alone_travel_m'], 2)} m trong 6 s.", "",
            grid_of(["", "Va chạm (% số cảnh)", "Khoảng hở nhỏ nhất (cm)", "P10 khoảng hở (cm)", "Bỏ sót xung đột (%)", "Phản ứng sớm (s)", "Nhường nhầm (%)", "Độ giật (m/s³)",
                     "Số lần dừng mỗi cảnh", "Quãng đường 6 s (m)"],
                    [[n, loop(n, "collisions"), loop(n, "min gap"), loop(n, "min gap P10"), loop(n, "missed conflicts"), loop(n, "lead time", 2), loop(n, "false yields"),
                      loop(n, "jerk"), loop(n, "stops", 2), loop(n, "travel", 2)] for n in names])]

    out += ["## Độ bền", "", ("Phần này chỉ dùng bản ghi gốc, không dùng các lần phát lại. " if passes else "") + "Nhiễu cộng vào vị trí của `/perception/tracked_objects` và `/perception/human_detections`, mất khung bỏ cả tin của từng cảm biến. "
            f"Sau đó chạy lại đúng `SensorFusion` của robot. Seed {facts['settings']['seed']}. Mỗi dòng dùng tập chung của các cấu hình trong bảng ở điều kiện đó.", ""]

    def hard(n, c, q, windows="-", digits=1):
        return cell(find(table="robustness", configuration=n, condition=c, group="all", windows=windows, measure=q), digits)
    for title, q, kind, digits in (("ADE (cm)", "ADE", "common", 1), ("FDE 1,2 s (cm)", "FDE@1.2", "common", 1),
                                   ("Không có dự báo (%)", "no forecast", "-", 1), ("Đổi ID mỗi lượt", "ID switches", "-", 2)):
        out += [grid_of([title, "Cửa sổ chung", *robust], [[f"nhiễu {a} cm, mất {b}%", facts["windows"][condition(a, b)]["common"],
                                                          *(hard(n, condition(a, b), q, kind, digits) for n in robust)] for a, b in grid])]
    again = facts["fusion_repeat"]
    out += [f"Kiểm tra phần chạy lại: khi không thêm nhiễu, bộ hợp nhất offline lệch bản ghi tối đa {number(again['worst_p95_cm'], 2)} cm (P95 của lượt xấu nhất) "
            f"và thiếu {number(again['missing_percent'], 2)}% số người.", ""]

    out += ["## Giới hạn", "", "- Người trong bag không phản ứng với robot ảo. Vòng kín cho thấy bộ lập kế hoạch dùng dự báo ra sao, không thay cho thử nghiệm thật.",
            "- Vòng kín không có tường hay vật cản, robot theo lệnh vận tốc tuyệt đối. Tình huống lối hẹp vì vậy dễ hơn thực tế.",
            "- Nhiễu và mất khung được thêm sau bộ theo dõi LiDAR và bộ phát hiện người, không phải vào tia quét hay ảnh.",
            "- Sai số của vị trí chuẩn nằm trong mọi số liệu ở trên."]
    if facts["excluded"]:
        out += [f"- {len(facts['excluded'])} lượt không được dùng: " + "; ".join(f"`{r['run']}` ({r['reason']})" for r in facts["excluded"][:20])]
    if facts["manifest"]["incomplete"]:
        out += ["- Manifest được chốt khi còn thiếu: " + "; ".join(facts["manifest"]["incomplete"])]
    out += ["", "## Định nghĩa", "", *(f"- **{k}**: {v}" for k, v in facts["definitions"].items()), ""]
    return "\n".join(out)
