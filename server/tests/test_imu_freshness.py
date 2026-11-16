import subprocess
from pathlib import Path
from uuid import uuid4

from server.tests.test_gateway import AUTH, poll, report, rig

ROOT = Path(__file__).resolve().parents[2]


def test_actual_imu_driver(tmp_path):
    binary = tmp_path / "imu-freshness"
    subprocess.run([
        "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I" + str(ROOT / "server/tests/imu_fakes"), "-I" + str(ROOT / "include"),
        str(ROOT / "server/tests/imu_freshness.cpp"), str(ROOT / "src/drivers/imu_driver.cpp"),
        "-o", str(binary),
    ], check=True, capture_output=True, text=True, timeout=20)
    subprocess.run([binary], check=True, capture_output=True, text=True, timeout=5)


def test_old_report_remains_compatible_and_age_uses_cache_clock(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    body = report(session)
    body["imu"].update(age_ms=20, last_update=4000000000, ax=0.0, mag_valid=False)
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 200
    clock.advance(.12)
    sample = client.get("/api/imu").json()
    assert sample["valid"] and sample["ax"] == 0 and not sample["mag_valid"]
    assert 139 <= sample["age_ms"] <= 140 and sample["reason"] == "OK"
    for _ in range(3):
        assert client.get("/api/imu").json()["last_update"] == 4000000000
    clock.advance(.2)
    sample = client.get("/api/imu").json()
    assert not sample["valid"] and sample["reason"] == "STALE" and sample["ax"] is None
    assert sample["age_ms"] >= 339
    clock.advance(.2)
    assert client.get("/api/imu").json()["reason"] == "TELEMETRY_LOST"


def test_no_new_sample_and_new_sample_sequence(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    body = report(session)
    body["imu"].update(initialized=True, has_sample=True, sample_seq=10,
                        read_status="NO_NEW_DATA", age_ms=10, mag_valid=False)
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 200
    clock.advance(.15)
    sample = client.get("/api/imu").json()
    assert sample["valid"] and sample["sample_seq"] == 10
    # Sending an unchanged physical sample must carry its accumulated device age.
    body["telemetry_seq"] = 2; body["imu"]["age_ms"] = 160
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 200
    clock.advance(.15)
    sample = client.get("/api/imu").json()
    assert sample["reason"] == "STALE" and sample["sample_seq"] == 10
    assert sample["last_update"] == 990
    body["telemetry_seq"] = 3
    body["imu"].update(sample_seq=11, last_update=1300, age_ms=0, read_status="OK")
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 200
    sample = client.get("/api/imu").json()
    assert sample["valid"] and sample["sample_seq"] == 11 and sample["age_ms"] == 0


def test_no_sample_read_failure_and_stale_are_distinct(rig):
    client, clock = rig
    assert client.get("/api/imu").json()["reason"] == "NO_SAMPLE"
    session = uuid4(); poll(client, session)
    body = report(session, imu={"connected": False, "initialized": False,
                               "read_error": True, "read_status": "UNAVAILABLE"})
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 200
    assert client.get("/api/imu").json()["reason"] == "UNAVAILABLE"
    body = report(session, telemetry_seq=2)
    body["imu"].update(initialized=True, has_sample=True, sample_seq=5, read_error=True,
                        read_status="I2C_ERROR", mag_valid=False)
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 200
    sample = client.get("/api/imu").json()
    assert sample["valid"] and sample["reason"] == "READ_ERROR" and sample["az"] == 9.8
    clock.advance(.31)
    sample = client.get("/api/imu").json()
    assert not sample["valid"] and sample["reason"] == "STALE" and sample["read_error"]
    assert sample["az"] is None and sample["sample_seq"] == 5
