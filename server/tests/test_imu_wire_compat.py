"""Exercise the actual ArduinoJson telemetry block against both backend schemas."""
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest
from pydantic import ValidationError
from fastapi import FastAPI
from fastapi.testclient import TestClient
from server.models.schemas import DeviceTelemetry
from server.tests.test_gateway import AUTH, move_body, poll, rig

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def baseline_schema(tmp_path_factory):
    path = tmp_path_factory.mktemp("legacy-schema") / "legacy_schemas.py"
    path.write_bytes(subprocess.check_output(
        ["git", "show", "13025a4:server/models/schemas.py"], cwd=ROOT, timeout=5))
    spec = importlib.util.spec_from_file_location("imu_wire_legacy_schemas", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.DeviceTelemetry


@pytest.fixture(scope="module")
def serialized_reports(tmp_path_factory):
    directory = tmp_path_factory.mktemp("imu-wire")
    source = (ROOT / "src/communication/device_client.cpp").read_text()
    start = source.index("  StaticJsonDocument<2048> doc;", source.index("bool DeviceClient::sendTelemetry()"))
    end = source.index("  if (doc.overflowed())", start)
    block = source[start:end]
    harness = r'''
#include <ArduinoJson.h>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include "communication/types.h"
#include "config/settings.h"
struct Address { std::string toString() { return "192.168.1.10"; } };
struct FakeWifi { Address localIP() { return {}; } } WiFi;
int main() {
  for (int scenario=0; scenario<7; ++scenario) {
    const char *session_="00000000-0000-4000-8000-000000000001";
    uint64_t telemetrySeq_=0;
    const uint32_t now=1000;
    Communication::RobotSnapshot snapshot;
    auto &reading=snapshot.imu;
    reading.connected=reading.initialized=true;
    reading.valid=reading.hasSample=reading.magValid=true;
    reading.lastUpdate=reading.lastMag=990;
    reading.sampleSeq=10;reading.readStatus="OK";
    reading.axes={0,0,9.80665f,1,2,3,11,12,13};
    snapshot.stopReason=nullptr;
    if (scenario==1) reading={}; // No sample, nullable axes.
    if (scenario==2) reading.lastUpdate=500; // Truly stale.
    if (scenario==3) { // Fresh last good sample with read failure.
      reading.readError=true;reading.readStatus="I2C_ERROR";
    }
    if (scenario==4) {
      reading.valid=reading.initialized=reading.connected=false;
      reading.readError=true;reading.readStatus="BUS_ERROR_TIMEOUT";
    }
    if (scenario==5) reading.axes[0]=std::numeric_limits<float>::quiet_NaN();
    if (scenario==6) reading.axes[6]=std::numeric_limits<float>::infinity();
''' + block + r'''
    if (doc.overflowed()) { std::cerr<<"outbound_json_overflow\n";return 1; }
    std::cerr<<"scenario="<<scenario<<" host_pool_bytes="<<doc.memoryUsage()<<" capacity="<<doc.capacity()<<"\n";
    std::string wire;
    serializeJson(doc,wire);
    std::cout<<wire<<"\n";
  }
}
'''
    cpp = directory / "wire.cpp"
    cpp.write_text(harness)
    binary = directory / "wire"
    subprocess.run([
        "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-I" + str(ROOT / "include"),
        "-I" + str(ROOT / ".pio/libdeps/esp32-s3-devkitc-1/ArduinoJson/src"),
        str(cpp), "-o", str(binary),
    ], check=True, capture_output=True, text=True, timeout=20)
    output = subprocess.run([binary], check=True, capture_output=True, text=True, timeout=5)
    print(output.stderr, end="")
    # Reject nonstandard JSON constants instead of Python json's permissive defaults.
    def reject_constant(value):
        raise AssertionError("Non-finite JSON: " + value)
    return [json.loads(line, parse_constant=reject_constant) for line in output.stdout.splitlines()]


def test_firmware_wire_matches_old_and_current_schema(serialized_reports, baseline_schema):
    for body in serialized_reports:
        for schema in (baseline_schema, DeviceTelemetry):
            schema.model_validate(body)
    imu = serialized_reports[0]["imu"]
    assert imu["valid"] and imu["ax"] == 0 and imu["age_ms"] == 10
    assert not serialized_reports[1]["imu"]["valid"]
    assert serialized_reports[1]["imu"]["last_update"] is None
    assert not serialized_reports[2]["imu"]["valid"]
    assert serialized_reports[2]["imu"]["age_ms"] == 500
    assert serialized_reports[3]["imu"]["valid"]  # Fresh last good sample.
    assert not serialized_reports[4]["imu"]["valid"]
    assert not serialized_reports[5]["imu"]["valid"]
    assert serialized_reports[5]["imu"]["ax"] is None
    assert serialized_reports[6]["imu"]["valid"]
    assert not serialized_reports[6]["imu"]["mag_valid"]


def test_added_metadata_breaks_the_original_backend(serialized_reports, baseline_schema):
    # Reproduce the five fields added by the previous IMU change: old firmware
    # worked with this strict schema, but firmware with these fields did not.
    body = json.loads(json.dumps(serialized_reports[0]))
    body["imu"].update(initialized=True, has_sample=True, sample_seq=10,
                       read_status="OK", read_error=False)
    with pytest.raises(ValidationError) as failure:
        baseline_schema.model_validate(body)
    assert {error["loc"][-1] for error in failure.value.errors()} == {
        "initialized", "has_sample", "sample_seq", "read_status", "read_error"}
    assert all(error["type"] == "extra_forbidden" for error in failure.value.errors())
    DeviceTelemetry.model_validate(body)


def test_legacy_http_endpoint_rejects_added_keys_but_accepts_fixed_wire(serialized_reports, baseline_schema):
    app = FastAPI()

    @app.post("/api/device/telemetry")
    def receive(body: baseline_schema):
        return {"ok": True}

    with TestClient(app) as client:
        original = serialized_reports[0]
        ack = client.post("/api/device/telemetry", json=original)
        assert ack.status_code == 200 and ack.json() == {"ok": True}
        extended = original | {"imu": original["imu"] | {
            "initialized": True, "has_sample": True, "sample_seq": 10,
            "read_status": "OK", "read_error": False}}
        rejected = client.post("/api/device/telemetry", json=extended)
        assert rejected.status_code == 422
        assert len(rejected.json()["detail"]) == 5


def test_real_wire_packet_gets_ack_without_revoking_move(rig, serialized_reports):
    client, _ = rig
    session = serialized_reports[0]["device_session"]
    poll(client, session)
    move = client.post("/api/move", json=move_body(client)).json()
    for seq, body in enumerate(serialized_reports, 1):
        body = body | {"telemetry_seq": seq}
        ack = client.post("/api/device/telemetry", json=body, headers=AUTH)
        assert ack.status_code == 200 and ack.json() == {"ok": True}
        current = client.get("/api/status").json()["requested_command"]
        assert current["seq"] == move["seq"] and current["control_epoch"] == move["control_epoch"]
        assert current["direction"] == "FORWARD"
