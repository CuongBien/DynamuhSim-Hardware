import subprocess
from pathlib import Path
from uuid import uuid4

import pytest
from server.tests.test_gateway import AUTH, move_body, poll, report, rig

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="session")
def firmware_policy(tmp_path_factory):
    binary = tmp_path_factory.mktemp("firmware-policy") / "policy"
    subprocess.run([
        "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(ROOT / "include"), str(ROOT / "server/tests/firmware_policy.cpp"),
        str(ROOT / "src/communication/command_lease.cpp"), "-o", str(binary),
    ], check=True, capture_output=True, text=True)
    return binary


def test_native_firmware_policy(firmware_policy):
    result = subprocess.run([firmware_policy], check=True, capture_output=True, text=True)
    assert "PASS:" in result.stdout


def test_motor_pipeline_disarm_watchdog_and_applied_pwm(tmp_path):
    binary = tmp_path / "motor-pipeline"
    subprocess.run([
        "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I", str(ROOT / "test/motor_driver/fakes"), "-I", str(ROOT / "include"),
        str(ROOT / "server/tests/motor_pipeline.cpp"),
        str(ROOT / "src/communication/command_lease.cpp"),
        str(ROOT / "src/drivers/motor_driver.cpp"), "-o", str(binary),
    ], check=True, capture_output=True, text=True, timeout=20)
    result = subprocess.run([binary], check=True, capture_output=True, text=True, timeout=5)
    assert "PASS:" in result.stdout


def run_frames(binary, frames):
    lines = [f"{c['server_id']} {c['control_epoch']} {c['seq']} {c['direction']} {c['speed']} {c['valid_for_ms']} {start} {now}"
             for c, start, now in frames]
    result = subprocess.run([binary, "--stream"], input="\n".join(lines) + "\n",
                            check=True, capture_output=True, text=True)
    return [list(map(int, line.split())) for line in result.stdout.splitlines()]


def test_backend_frames_consumed_by_real_firmware_policy(rig, firmware_policy):
    client, clock = rig
    session = uuid4()
    stopped = poll(client, session).json()
    command = client.post("/api/move", json=move_body(client, direction="STRAFE_LEFT")).json()
    clock.advance(0.1)
    duplicate = poll(client, session).json()
    clock.advance(0.25)
    expired = poll(client, session).json()
    frames = run_frames(firmware_policy, [(stopped, 1000, 1010), (command, 1020, 1040),
                                         (duplicate, 1120, 1140), (expired, 1370, 1380)])
    assert all(frame[0] == 1 for frame in frames)
    assert frames[1][2:] == [-63, 63, 63, -63]
    assert frames[1][1] == frames[2][1] # Poll did not extend device deadline.
    assert frames[3][2:] == [0, 0, 0, 0]


def test_phase3_offline_imu_contract_does_not_block_device_online(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    payload = report(session, imu={"connected": False, "valid": False},
                     error="Motor output disarmed: verify hardware before enabling")
    assert client.post("/api/device/telemetry", json=payload, headers=AUTH).status_code == 200
    assert client.get("/api/status").json()["device_online"] is True
    assert client.get("/api/status").json()["state"] == "STOPPED"
    assert client.get("/api/imu").json()["ax"] is None
    assert client.get("/api/motors").json()["FL"]["commanded_speed"] == 0
    clock.advance(0.6)
    assert client.get("/api/status").json()["device_online"] is True
    assert client.get("/api/motors").json()["FL"]["commanded_speed"] is None
    clock.advance(1.5)
    assert client.get("/api/status").json()["device_online"] is False
    assert client.get("/api/health").json()["phase"] == 3
