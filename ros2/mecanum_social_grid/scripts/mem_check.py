#!/usr/bin/python3
"""Read-only RAM check for the running stack on the Jetson. Standard library only.

used = MemTotal - MemAvailable. On Jetson the GPU (CUDA, TensorRT) allocates from the
same RAM, so this includes YOLO26n memory that no process RSS shows.
Exit code 0 when the peak stays below --limit-gib, 1 otherwise.
"""

import argparse
import json
import os
import subprocess
import sys
import time
from collections import defaultdict

GIB = 1024**3


def meminfo():
    values = {}
    with open("/proc/meminfo") as f:
        for line in f:
            key, rest = line.split(":", 1)
            values[key] = int(rest.split()[0]) * 1024
    return values


def label(pid):
    """Readable name: the ROS executable or Python script, not the interpreter."""
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            argv = [a.decode(errors="replace") for a in f.read().split(b"\0") if a]
    except OSError:
        return None
    if len(argv) == 1:
        argv = argv[0].split()  # some programs rewrite argv into one string
    if not argv:
        return None
    exe = os.path.basename(argv[0])
    if exe.startswith("python"):
        script = next((a for a in argv[1:] if a.endswith(".py") or "/bin/ros2" in a), None)
        if script and script.endswith("ros2"):
            return "ros2 " + " ".join(argv[2:4])
        return os.path.basename(script) if script else exe
    return exe


def rss_by_label():
    totals = defaultdict(int)
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            with open(f"/proc/{pid}/status") as f:
                rss = next((int(line.split()[1]) * 1024 for line in f if line.startswith("VmRSS:")), 0)
        except OSError:
            continue
        name = label(pid)
        if name and rss:
            totals[name] += rss
    return totals


def oom_events():
    try:
        out = subprocess.run(
            ["journalctl", "-k", "-b", "--no-pager", "-q", "--grep", "Out of memory|oom-kill"],
            capture_output=True, text=True, timeout=10,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if out.returncode not in (0, 1):
        return None  # no permission: run with sudo to include kernel OOM events
    return [line for line in out.stdout.splitlines() if line.strip()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--limit-gib", type=float, default=6.0)
    parser.add_argument("--top", type=int, default=12)
    args = parser.parse_args()
    if args.seconds <= 0 or args.interval <= 0:
        parser.error("Durations must be positive")

    total = meminfo()["MemTotal"]
    peak_used, peak_at, peak_swap = 0, 0.0, 0
    peak_rss = defaultdict(int)
    rss_at_peak = {}
    start = time.monotonic()
    print(f"Sampling RAM for {args.seconds:.0f}s. Exercise the robot as in a real run.", file=sys.stderr, flush=True)
    while True:
        now = time.monotonic() - start
        m = meminfo()
        used = m["MemTotal"] - m["MemAvailable"]
        swap = m.get("SwapTotal", 0) - m.get("SwapFree", 0)
        procs = rss_by_label()
        for name, rss in procs.items():
            peak_rss[name] = max(peak_rss[name], rss)
        if used >= peak_used:
            peak_used, peak_at, rss_at_peak = used, now, procs
        peak_swap = max(peak_swap, swap)
        if now >= args.seconds:
            break
        time.sleep(args.interval)

    attributed = sum(rss_at_peak.values())
    top = sorted(peak_rss.items(), key=lambda kv: kv[1], reverse=True)[: args.top]
    events = oom_events()
    ok = peak_used < args.limit_gib * GIB and not events
    print(json.dumps({
        "mem_total_gib": round(total / GIB, 2),
        "peak_used_gib": round(peak_used / GIB, 2),
        "peak_at_s": round(peak_at, 1),
        "limit_gib": args.limit_gib,
        "headroom_gib": round((total - peak_used) / GIB, 2),
        "peak_swap_used_gib": round(peak_swap / GIB, 2),
        # GPU/NvMap allocations and kernel buffers show up here, not in process RSS.
        "not_in_process_rss_gib": round(max(0, peak_used - attributed) / GIB, 2),
        "top_processes_peak_rss_mib": {k: round(v / 2**20) for k, v in top},
        "kernel_oom_events": events if events is not None else "unknown (run with sudo)",
        "pass": ok,
    }, indent=2, ensure_ascii=False))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
