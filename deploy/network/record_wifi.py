#!/usr/bin/env python3
"""Log Jetson Wi-Fi link metadata locally, without ROS, scans or robot commands."""
import argparse
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import re
import subprocess
import time


def read(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return ""


def run(*args):
    try:
        return subprocess.check_output(args, text=True, stderr=subprocess.DEVNULL,
                                       timeout=1.5, env=dict(os.environ, LC_ALL="C"))
    except (OSError, subprocess.SubprocessError):
        return ""


def value(pattern, text):
    match = re.search(pattern, text)
    return match[1] if match else ""


def read_link(link, signal):
    result = {
        "link": "up" if "Connected to " in link else "down" if "Not connected" in link else "unknown",
        "bssid": value(r"Connected to ([\da-fA-F:]+)", link),
        "freq_mhz": value(r"freq:\s*([0-9.]+)", link),
        "rssi_dbm": value(r"signal:\s*(-?\d+)", link),
        "tx_mbps": value(r"tx bitrate:\s*([0-9.]+)", link),
    }
    pairs = re.findall(r"rx_ofdm_pwr:(-?\d+).*?rx_ofdm_snr:(-?\d+)", signal)
    for i in range(2):
        power, snr = pairs[i] if i < len(pairs) and result["link"] == "up" else ("", "")
        result[f"rf{i}_dbm"], result[f"snr{i}_db"] = power, snr
    return result


def sample(iface, probe):
    net = Path("/sys/class/net") / iface
    rtl = Path("/proc/net/rtl88x2ce") / iface
    row = {"time": datetime.now().astimezone().isoformat(timespec="milliseconds"),
           "uptime_s": round(time.monotonic(), 2)}
    link = run("iw", "dev", iface, "link")
    row.update(read_link(link, read(rtl / "rx_signal")))
    routes = json.loads(run("ip", "-j", "-4", "route", "show", "default", "dev", iface) or "[]")
    route = routes[0] if routes else {}
    gateway = route.get("gateway", "")
    row.update(ip=route.get("prefsrc", ""), gateway=gateway, ping_ms="")
    if probe and gateway and row["link"] == "up":
        reply = run("ping", "-I", iface, "-c", "1", "-n", "-W", "1", gateway)
        row["ping_ms"] = value(r"time[=<]([0-9.]+)", reply) or "no_reply"
    for stat in ["rx_bytes", "tx_bytes", "rx_dropped", "tx_dropped", "rx_errors", "tx_errors"]:
        row[stat] = read(net / "statistics" / stat)
    row["ips_enter"] = value(r"IPS enter count:(\d+)", read(rtl / "ps_info"))
    port = (net / "device").resolve().parent
    row["pcie_fatal"] = read(port / "aer_rootport_total_err_fatal")
    for i in (1, 2, 3):
        row[f"oc{i}"] = next((read(p) for p in Path("/sys/class/hwmon").glob(f"hwmon*/oc{i}_event_cnt")), "")
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--iface", default="wlP1p1s0")
    parser.add_argument("--seconds", type=int, default=900)
    parser.add_argument("--ping", action="store_true", help="Also ping only the current Wi-Fi gateway")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.iface) or not 1 <= args.seconds <= 86400:
        parser.error("Invalid network interface or duration")
    os.umask(0o077)
    folder = Path.home() / ".local/state/dynamuhsim/logs"
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / f"wifi-{datetime.now():%Y%m%d-%H%M%S}-{os.getpid()}.csv"
    print(target, flush=True)
    end = time.monotonic() + args.seconds
    with target.open("x", newline="", buffering=1) as output:
        writer = None
        while time.monotonic() < end:
            start = time.monotonic()
            row = sample(args.iface, args.ping)
            if writer is None:
                writer = csv.DictWriter(output, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            time.sleep(max(0, 1 - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
