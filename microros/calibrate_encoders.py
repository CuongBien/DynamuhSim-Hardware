#!/usr/bin/env python3
"""Interactive 4-wheel encoder calibration helper via /dynamuhsim/diagnostics."""

import argparse
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

try:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
except ImportError as exc:
    sys.stderr.write(
        "Khong import duoc rclpy/diagnostic_msgs.\n"
        "Hay chay truoc: source /opt/ros/jazzy/setup.bash\n"
        f"Chi tiet: {exc}\n"
    )
    raise SystemExit(1)

TICK_RE = re.compile(r"ticks=(-?\d+),(-?\d+),(-?\d+),(-?\d+)")
WHEEL_NAMES = ("FL", "FR", "RL", "RR")


class DiagnosticsReader(Node):
    """Subscribe to /dynamuhsim/diagnostics and keep latest encoder tick snapshot."""

    def __init__(self) -> None:
        super().__init__("dynamuhsim_encoder_calibrator")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._lock = threading.Lock()
        self.latest_ticks: tuple[int, int, int, int] | None = None
        self.latest_imu = "UNKNOWN"
        self.updated_at = 0.0
        self.create_subscription(DiagnosticArray, "/dynamuhsim/diagnostics", self._on_diag, qos)

    def _on_diag(self, msg: DiagnosticArray) -> None:
        if not msg.status:
            return
        values = {kv.key: kv.value for kv in msg.status[0].values}
        enc = values.get("encoder_available", "")
        match = TICK_RE.search(enc)
        if not match:
            return
        ticks = tuple(int(match.group(i)) for i in range(1, 5))
        with self._lock:
            self.latest_ticks = ticks  # type: ignore[assignment]
            self.latest_imu = values.get("imu_status", "UNKNOWN")
            self.updated_at = time.monotonic()

    def snapshot(self, max_age_s: float = 3.0) -> tuple[tuple[int, int, int, int] | None, str]:
        with self._lock:
            if self.latest_ticks is None or (time.monotonic() - self.updated_at) > max_age_s:
                return None, self.latest_imu
            return self.latest_ticks, self.latest_imu


def port_busy(port: str) -> bool:
    if not os.path.exists(port) or shutil.which("fuser") is None:
        return False
    res = subprocess.run(["fuser", port], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return res.returncode == 0


def start_agent(port: str, baud: int) -> subprocess.Popen[bytes] | None:
    if port_busy(port):
        print(f"[INFO] Cong {port} da co tien trinh giu (co the micro_ros_agent dang chay), dung luon.")
        return None
    if shutil.which("micro_ros_agent") is None and shutil.which("ros2") is None:
        raise RuntimeError("Khong tim thay micro_ros_agent. Hay source ~/dynamuhsim_agent_ws/install/setup.bash")
    cmd = (
        ["micro_ros_agent", "serial", "--dev", port, "-b", str(baud), "-v2"]
        if shutil.which("micro_ros_agent")
        else ["ros2", "run", "micro_ros_agent", "micro_ros_agent", "serial", "--dev", port, "-b", str(baud), "-v2"]
    )
    print(f"[INFO] Dang khoi dong micro_ros_agent tren {port} ({baud} baud)...")
    return subprocess.Popen(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def stop_agent(proc: subprocess.Popen[bytes] | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=2.0)
    except Exception:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except Exception:
            pass


def wait_for_ticks(node: DiagnosticsReader, timeout_s: float = 15.0) -> tuple[int, int, int, int]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        ticks, imu = node.snapshot()
        if ticks is not None:
            print(f"[OK] Da nhan diagnostics! ticks={ticks}, imu_status={imu}")
            return ticks
        time.sleep(0.2)
    raise TimeoutError("Khong nhan duoc /dynamuhsim/diagnostics. Kiem tra ESP32-S3 va cong USB.")


def prompt_float(message: str, default: float) -> float:
    raw = input(message).strip()
    if not raw:
        return default
    val = float(raw)
    if val <= 0:
        raise ValueError("Gia tri phai > 0")
    return val


def main() -> int:
    parser = argparse.ArgumentParser(description="Do nhanh encoder 4 banh bang cach day thang xe 1m.")
    parser.add_argument("--port", default="/dev/ttyACM0", help="Cong serial ESP32-S3 (mac dinh /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate (mac dinh 115200)")
    parser.add_argument("--no-agent", action="store_true", help="Khong tu bat micro_ros_agent")
    args = parser.parse_args()

    agent_proc: subprocess.Popen[bytes] | None = None
    if not args.no_agent:
        agent_proc = start_agent(args.port, args.baud)

    rclpy.init()
    node = DiagnosticsReader()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        print("\n=== BUOC 1: CHO KET NOI DIAGNOSTICS ===")
        wait_for_ticks(node)

        input("\nDat xe ngay vach xuat phat (khong cham banh), nhan ENTER de chot moc dau...")
        start_ticks = wait_for_ticks(node, timeout_s=5.0)
        print(f"Moc dau (FL, FR, RL, RR): {start_ticks}")

        dist_m = prompt_float(
            "\nBay gio day thang xe TIEN LEN dung quang duong D (met), "
            "nhap D roi nhan ENTER [mac dinh 1.0]: ",
            1.0,
        )
        end_ticks = wait_for_ticks(node, timeout_s=5.0)
        print(f"Moc cuoi (FL, FR, RL, RR): {end_ticks}")

        deltas = [end_ticks[i] - start_ticks[i] for i in range(4)]
        signs = [1 if d >= 0 else -1 for d in deltas]
        abs_deltas = [abs(d) for d in deltas]
        if any(d == 0 for d in abs_deltas):
            print("\n[CANH BAO] Co banh delta = 0! Kiem tra lai day encoder banh do.")

        diam_mm = prompt_float("\nNhap duong kinh banh xe (mm) [mac dinh 60]: ", 60.0)
        radius_m = (diam_mm / 1000.0) / 2.0
        circumference_m = math.pi * (diam_mm / 1000.0)

        print("\n=== KET QUA DO ===")
        per_wheel_cpr = []
        for i, name in enumerate(WHEEL_NAMES):
            ticks_per_m = abs_deltas[i] / dist_m
            cpr = ticks_per_m * circumference_m
            per_wheel_cpr.append(cpr)
            print(
                f"  {name}: delta={deltas[i]:+d} ticks | sign={signs[i]:+d} | "
                f"{ticks_per_m:.1f} ticks/m | ~{cpr:.1f} counts/rev"
            )

        valid_cpr = [c for c in per_wheel_cpr if c > 0]
        mean_cpr = sum(valid_cpr) / len(valid_cpr) if valid_cpr else 0.0
        print(f"\nTrung binh countsPerRev = {mean_cpr:.1f} (radiusM = {radius_m:.4f} m)")
        print("\n--- Doan cau hinh goi y cho include/microros/config.h ---")
        print(f"sign = {{{signs[0]}, {signs[1]}, {signs[2]}, {signs[3]}}}")
        print(f"countsPerRev = {mean_cpr:.1f}")
        print(f"radiusM = {radius_m:.4f}")
        return 0
    except KeyboardInterrupt:
        print("\nDa huy.")
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_agent(agent_proc)


if __name__ == "__main__":
    raise SystemExit(main())
