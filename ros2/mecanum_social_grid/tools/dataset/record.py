"""Ghi các lượt đi bộ thành bag MCAP. Chỉ nghe topic, không phát lệnh nào. Robot đứng yên.

record.py cat_ngang --people P01 --session S01 --runs 4
record.py hai_nguoi_cat_nhau --people P01 P02 --session S01 --runs 5
record.py hieu_chuan --session S01                                      cọc, không có người

Mỗi lượt: kiểm tra trước, Enter để ghi, kiểm tra bag. Ctrl+C dừng và đánh dấu lượt là bỏ.
"""

import argparse
import os
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import time

from check import check_run
from common import (CALIBRATION, DISK_RESERVE, OPTIONAL, PERSON, ROOT, SCENARIOS, SESSION, TOPICS, Watch, print_report,
                    read_json, run_folders, session_split, write_json)

HERE = Path(__file__).resolve().parent
# Upper bound: an uncompressed 13 x 120 x 120 grid at 20 Hz and the small topics.
BYTES_PER_SECOND = 5 * 10**6
# The recorder stalls once for about 0.3 s right after it has subscribed. That must be over before the run starts.
COUNTDOWN_S = 3
SECOND = 10**9


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scenario", choices=SCENARIOS, help="; ".join(f"{k}: {v[0]}" for k, v in SCENARIOS.items()))
    parser.add_argument("--people", nargs="+", default=[], metavar="P01", help="mã ẩn danh, không dùng tên thật")
    parser.add_argument("--session", required=True, metavar="S01", help="mã buổi")
    parser.add_argument("--runs", type=int, default=1, help="số lượt")
    parser.add_argument("--seconds", type=float, default=20, help="thời gian ghi mỗi lượt")
    parser.add_argument("--root", type=Path, default=ROOT, help="thư mục dữ liệu, ngoài repo")
    parser.add_argument("--note", default="", help="ghi chú: vị trí, ánh sáng. Không ghi tên người")
    parser.add_argument("--moving", action="store_true", help="cho phép robot di chuyển. Mặc định robot phải đứng yên")
    parser.add_argument("--auto", action="store_true", help="không chờ Enter")
    args = parser.parse_args(argv)
    args.root = args.root.expanduser().resolve()
    if any(not PERSON.fullmatch(p) for p in args.people) or len(set(args.people)) != len(args.people):
        parser.error("mã người phải khác nhau và có dạng P01")
    if len(args.people) != SCENARIOS[args.scenario][1]:
        parser.error(f"{args.scenario} cần {SCENARIOS[args.scenario][1]} người")
    if not SESSION.fullmatch(args.session):
        parser.error("mã buổi phải có dạng S01")
    if args.runs < 1 or args.seconds < 3:
        parser.error("cần ít nhất 1 lượt và 3 giây")
    args.people.sort()
    return args


def next_name(root, session, scenario, people):
    prefix = f"{session}_{scenario}_{'-'.join(people) or 'khong-nguoi'}_"
    # Folders without run.json count too, so nothing is ever overwritten.
    used = [int(p.name[len(prefix):]) for p in (Path(root) / session).glob(prefix + "[0-9][0-9]")]
    return f"{prefix}{max(used, default=0) + 1:02d}"


# State of the computer

def disk_needed(runs, seconds):
    return int(DISK_RESERVE + runs * seconds * BYTES_PER_SECOND)


def git(repo, *args):
    return subprocess.run(["git", "-C", str(repo), *args], capture_output=True, check=True).stdout


def code_state(folder):
    """Commit and uncommitted changes of the repository, and the diff that restores them."""
    repo = git(folder, "rev-parse", "--show-toplevel").decode().strip()
    diff = git(repo, "diff", "HEAD", "--binary")
    return {"commit": git(repo, "rev-parse", "HEAD").decode().strip(),
            "branch": git(repo, "branch", "--show-current").decode().strip(),
            "modified": git(repo, "diff", "HEAD", "--name-only").decode().splitlines(),
            "untracked": git(repo, "ls-files", "--others", "--exclude-standard").decode().splitlines()}, diff


def other_code(scripts, installed):
    """Installed Python files that differ from the repository, so its commit does not describe the running nodes."""
    return sorted(p.name for p in Path(installed).glob("*.py")
                  if not (Path(scripts) / p.name).is_file() or p.read_bytes() != (Path(scripts) / p.name).read_bytes())


def code_warnings(folder, state, installed):
    """Signs that the running nodes are older than the checked out code."""
    result = []
    if state["untracked"]:
        result.append(f"{len(state['untracked'])} file chưa vào git nên không khôi phục được từ metadata")
    try:
        moved = int(git(folder, "log", "-g", "-1", "--date=unix", "--format=%gd").decode().split("{")[1].split("}")[0])
    except (IndexError, ValueError, subprocess.CalledProcessError):
        return result
    if max((p.stat().st_mtime for p in (installed / "lib").glob("*.so")), default=0) < moved:
        result.append("Phần C++ được build trước lần đổi commit gần nhất. Chạy lại setup_social.sh nếu code đã khác")
    table = subprocess.run(["ps", "-eo", "etimes,args"], capture_output=True, text=True).stdout.splitlines()[1:]
    ages = [int(line.split(None, 1)[0]) for line in table if "stgcnn_node.py" in line or "/social_stgcnn" in line]
    if ages and time.time() - max(ages) < moved:
        result.append("Node dự báo khởi động trước lần đổi commit gần nhất")
    return result


def machine():
    try:
        return Path("/proc/device-tree/model").read_text().strip("\0\n ")
    except OSError:
        return platform.machine()


# ROS

def preflight(moving, seconds=3.0, discovery=6.0):
    """Listen to every topic for a moment. Creates subscriptions only."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rosidl_runtime_py.utilities import get_message

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("dataset_preflight")
    try:
        watch = Watch(0, 0)
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, limit in TOPICS.items():
            node.create_subscription(get_message(limit.kind), topic,
                                     lambda msg, topic=topic: watch.add(topic, time.time_ns(), msg),
                                     latched if topic == "/tf_static" else qos_profile_sensor_data)
        until = time.monotonic() + discovery
        needed = [t for t in TOPICS if t not in OPTIONAL]
        while time.monotonic() < until and not all(node.count_publishers(t) for t in needed):
            rclpy.spin_once(node, timeout_sec=.05)
        until = time.monotonic() + 1  # let every match finish before the window opens
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        watch.start = time.time_ns()
        watch.end = watch.start + int(seconds * SECOND)
        while time.time_ns() < watch.end:
            rclpy.spin_once(node, timeout_sec=.05)
        report = watch.report(moving)
        for topic in TOPICS:
            if topic not in ("/tf", "/tf_static", "/cmd_vel") and node.count_publishers(topic) > 1:
                report["errors"].append(f"{topic}: {node.count_publishers(topic)} node cùng phát, có thể còn phiên cũ")
        return report
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def start_bag(run):
    """Start ros2 bag and wait until it has subscribed to every topic that has a publisher now."""
    log = open(run / "bag.log", "w")
    process = subprocess.Popen(
        ["ros2", "bag", "record", "--storage", "mcap", "--storage-preset-profile", "zstd_fast", "--disable-keyboard-controls",
         "--output", str(run / "bag"), "--topics", *TOPICS],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    return process, log


def wait_for_bag(process, run, topics, timeout=20):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        if process.poll() is not None:
            raise RuntimeError(f"ros2 bag record dừng sớm, xem {run / 'bag.log'}")
        text = (run / "bag.log").read_text()
        if all(f"Subscribed to topic '{t}'" in text for t in topics):
            return
        time.sleep(.1)
    raise RuntimeError(f"ros2 bag record không nhận đủ topic sau {timeout} s, xem {run / 'bag.log'}")


def stop_bag(process, log):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(30)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(10)
    log.close()


def record_run(run, meta, diff, seconds, countdown):
    """Record one run. run.json always tells how it ended."""
    run.mkdir(parents=True)
    meta |= {"run": run.name, "status": "aborted", "started_ns": time.time_ns(), "ended_ns": time.time_ns()}
    write_json(run / "run.json", meta)
    if diff:
        (run / "code.diff").write_bytes(diff)
    process, log = start_bag(run)
    try:
        wait_for_bag(process, run, [t for t, row in meta["preflight"]["topics"].items() if row["count"]])
        for left in range(countdown, 0, -1):
            print(f"  {left}...", flush=True)
            time.sleep(1)
        time.sleep(.5)
        meta["started_ns"] = time.time_ns()
        print(f"  ĐANG GHI {run.name} ({seconds:g} s)", flush=True)
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            if process.poll() is not None:
                raise RuntimeError(f"ros2 bag record dừng giữa chừng, xem {run / 'bag.log'}")
            time.sleep(.05)
        meta |= {"ended_ns": time.time_ns(), "status": "recorded"}
        print("  HẾT LƯỢT", flush=True)
        time.sleep(.5)
    finally:
        if meta["status"] == "aborted":
            meta["ended_ns"] = time.time_ns()
        stop_bag(process, log)
        write_json(run / "run.json", meta)


def ask(text, auto):
    """False when the operator quits."""
    return auto or input(f"{text} (Enter tiếp tục, q thoát) ").strip().lower() != "q"


def main():
    args = arguments()
    try:
        split = session_split(args.root, args.session, args.people)
    except ValueError as error:
        sys.exit(f"LỖI: {error}")
    if subprocess.run(["git", "-C", str(args.root), "rev-parse"], capture_output=True).returncode == 0:
        sys.exit(f"LỖI: {args.root} nằm trong một kho git. Đặt dữ liệu ra ngoài")
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    try:
        installed = Path(get_package_prefix("mecanum_social_grid"))
    except PackageNotFoundError:
        sys.exit("LỖI: chưa source workspace của robot (install/local_setup.bash)")
    if other := other_code(HERE.parents[1] / "scripts", installed / "lib/mecanum_social_grid"):
        sys.exit(f"LỖI: workspace {installed} không build từ repo này nên commit sẽ ghi sai. Khác ở: {', '.join(other)}\n"
                 "Chạy record.py trong repo đã build workspace đó, hoặc chạy lại setup_social.sh")
    state, diff = code_state(HERE)
    warnings = code_warnings(HERE, state, installed)
    print(f"Commit {state['commit'][:9]} ({state['branch']}), {len(state['modified'])} file sửa chưa commit")
    for line in warnings:
        print(f"  LƯU Ý: {line}")
    good = done = 0
    while done < args.runs:
        free, need = shutil.disk_usage(args.root).free, disk_needed(args.runs - done, args.seconds)
        if free < need:
            sys.exit(f"LỖI: ổ đĩa còn {free / 1e9:.1f} GB, cần {need / 1e9:.1f} GB")
        print(f"\n{SCENARIOS[args.scenario][0]}, lượt {done + 1}/{args.runs}. Đang kiểm tra topic...", flush=True)
        report = preflight(args.moving)
        print_report(report)
        if report["errors"]:
            if args.auto or not ask("Chưa ghi được. Sửa lỗi rồi thử lại", False):
                return 1
            continue
        if not ask("Sẵn sàng ghi", args.auto):
            break
        run = args.root / args.session / next_name(args.root, args.session, args.scenario, args.people)
        meta = {"session": args.session, "scenario": args.scenario, "people": args.people, "split": split,
                "moving": args.moving, "note": args.note, "machine": machine(), "code": {**state, "warnings": warnings},
                "disk_free_bytes": free, "preflight": report}
        try:
            record_run(run, meta, diff, args.seconds, COUNTDOWN_S)
        except RuntimeError as error:
            sys.exit(f"LỖI: {error}")
        done += 1
        result = check_run(run)
        print_report(result)
        print(f"  {'ĐẠT' if result['ok'] else 'KHÔNG ĐẠT, cần ghi bù'}: {run}")
        good += result["ok"]
    print(f"\n{good}/{done} lượt đạt")
    return int(good < args.runs)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit("\nĐã dừng. Lượt đang ghi được đánh dấu là bỏ (aborted)")
