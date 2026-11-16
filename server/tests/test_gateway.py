from uuid import uuid4

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from server.config import Settings
from server.main import create_app

TOKEN = "test-only-not-a-deployment-secret-123456789"
AUTH = {"Authorization": "Bearer " + TOKEN}


class Clock:
    value = 100.0
    def __call__(self):
        return self.value
    def advance(self, seconds):
        self.value += seconds


@pytest.fixture
def rig():
    clock = Clock()
    app = create_app(Settings(device_token=TOKEN), clock)
    with TestClient(app, client=("127.0.0.1", 12345)) as client:
        yield client, clock


def poll(client, session):
    return client.get("/api/device/command", params={"device_session": str(session)}, headers=AUTH)


def move_body(client, **changes):
    body = {"direction": "FORWARD", "speed": 25,
            "control_epoch": client.get("/api/status").json()["control_epoch"],
            "hold_id": str(uuid4()), "client_seq": 1}
    return body | changes


def report(session, **changes):
    # Explicit synthetic test fixture; never served as live telemetry by default.
    return {"device_session": str(session), "telemetry_seq": 1, "uptime_ms": 1000,
            "state": "STOPPED", "ip": "192.168.1.50",
            "imu": {"connected": True, "valid": True, "last_update": 990, "age_ms": 10,
                    "ax": 0.1, "ay": 0.2, "az": 9.8, "gx": 1, "gy": 2, "gz": 3,
                    "mag_valid": True, "mag_age_ms": 10, "mx": 11, "my": 12, "mz": 13},
            "motors": {w: {"commanded_speed": 0} for w in ("FL", "FR", "RL", "RR")}} | changes


def test_startup_offline_static_and_no_fake_data(rig):
    client, _ = rig
    assert client.get("/").status_code == 200
    for asset in ("app.js", "style.css"):
        assert client.get("/static/" + asset).status_code == 200
    assert client.get("/api/health").json()["firmware_link_implemented"] is True
    assert client.get("/api/status").json()["device_online"] is False
    imu = client.get("/api/imu").json()
    assert not imu["ok"] and imu["az"] is None and imu["mx"] is None
    assert client.get("/api/motors").json()["FR"]["commanded_speed"] is None
    assert client.post("/api/move", json=move_body(client)).status_code == 503
    assert client.post("/api/stop").json()["direction"] == "STOP"


def test_device_auth_and_session(rig):
    client, _ = rig
    session = uuid4()
    assert client.get("/api/device/command", params={"device_session": session}).status_code == 401
    assert client.post("/api/device/telemetry", json=report(session)).status_code == 401
    assert client.post("/api/device/telemetry", json=report(session), headers=AUTH).status_code == 409
    assert poll(client, session).json()["direction"] == "STOP"
    assert client.post("/api/device/telemetry", json=report(session), headers=AUTH).status_code == 200
    assert client.post("/api/device/telemetry", json=report(session), headers=AUTH).status_code == 409
    assert client.post("/api/device/telemetry", json=report(uuid4()), headers=AUTH).status_code == 409


@pytest.mark.parametrize("changes", [{"speed": -1}, {"speed": 101}, {"speed": True}, {"speed": "25"},
                                    {"speed": 2.5}, {"direction": "FLY"}, {"direction": "STOP", "speed": 25},
                                    {"client_seq": 0}, {"control_epoch": "bad"}, {"extra": 1}])
def test_move_validation(rig, changes):
    client, _ = rig
    poll(client, uuid4())
    assert client.post("/api/move", json=move_body(client, **changes)).status_code == 422


@pytest.mark.parametrize("direction", ["FORWARD", "BACKWARD", "STRAFE_LEFT", "STRAFE_RIGHT", "ROTATE_LEFT", "ROTATE_RIGHT"])
def test_all_motion_commands_and_sequences(rig, direction):
    client, clock = rig
    session = uuid4()
    first = poll(client, session).json()
    body = move_body(client, direction=direction)
    command = client.post("/api/move", json=body).json()
    assert command["seq"] > first["seq"] and command["direction"] == direction
    assert 0 < command["valid_for_ms"] <= 300
    clock.advance(0.1)
    polled = poll(client, session).json()
    assert polled["seq"] == command["seq"] and polled["valid_for_ms"] <= 200
    assert client.post("/api/move", json=body).status_code == 409
    renewed = client.post("/api/move", json=body | {"client_seq": 2}).json()
    assert renewed["seq"] > command["seq"]


def test_polling_does_not_extend_browser_lease(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    body = move_body(client)
    client.post("/api/move", json=body)
    for _ in range(4):
        clock.advance(0.1)
        result = poll(client, session).json()
    assert result["direction"] == "STOP" and result["valid_for_ms"] == 0
    assert client.post("/api/move", json=body | {"client_seq": 2}).status_code == 409


def test_stop_rejects_late_heartbeat_and_other_holds(rig):
    client, _ = rig
    poll(client, uuid4())
    body = move_body(client)
    assert client.post("/api/move", json=body).status_code == 200
    assert client.post("/api/move", json=move_body(client)).status_code == 409
    stopped = client.post("/api/stop").json()
    assert stopped["direction"] == "STOP"
    assert client.post("/api/move", json=body | {"client_seq": 2}).status_code == 409
    assert client.post("/api/move", json=move_body(client)).status_code == 200


def test_sub_millisecond_lease_never_returns_motion_with_zero_ttl(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    client.post("/api/move", json=move_body(client))
    clock.advance(0.2995)
    status = client.get("/api/status").json()
    assert status["control_epoch"] == status["requested_command"]["control_epoch"]
    response = poll(client, session).json()
    assert response["direction"] == "STOP" and response["valid_for_ms"] == 0


def test_offline_and_reconnect_clear_motion(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    body = move_body(client); client.post("/api/move", json=body)
    clock.advance(0.6)
    assert client.get("/api/status").json()["device_online"] is True
    assert client.get("/api/status").json()["requested_command"]["direction"] == "STOP"
    clock.advance(1.5)
    assert client.get("/api/status").json()["device_online"] is False
    assert poll(client, session).json()["direction"] == "STOP"
    assert client.post("/api/move", json=body | {"client_seq": 2}).status_code == 409
    client.post("/api/move", json=move_body(client))
    assert poll(client, uuid4()).json()["direction"] == "STOP"


def test_restart_does_not_restore_motion(rig):
    client, _ = rig
    poll(client, uuid4()); client.post("/api/move", json=move_body(client))
    old_id = client.get("/api/status").json()["server_id"]
    with TestClient(create_app(Settings(device_token=TOKEN)), client=("127.0.0.1", 1)) as restarted:
        assert restarted.get("/api/status").json()["server_id"] != old_id
        assert poll(restarted, uuid4()).json()["direction"] == "STOP"


def test_telemetry_real_values_stale_null_and_no_fake_rpm(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    assert client.post("/api/device/telemetry", json=report(session), headers=AUTH).status_code == 200
    imu = client.get("/api/imu").json()
    assert imu["ok"] and imu["az"] == 9.8 and imu["mx"] == 11
    assert client.get("/api/motors").json()["FR"]["rpm"] is None
    clock.advance(0.31); poll(client, session)
    imu = client.get("/api/imu").json()
    assert not imu["ok"] and imu["az"] is None and imu["mx"] is None
    clock.advance(0.3)
    assert client.get("/api/motors").json()["FL"]["commanded_speed"] is None
    assert not client.get("/api/imu").json()["connected"]


def test_telemetry_validation(rig):
    client, _ = rig
    session = uuid4(); poll(client, session)
    body = report(session)
    body["motors"]["FR"]["commanded_speed"] = 256
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 422
    body = report(session); body["imu"]["az"] = None
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 422
    body = report(session); body["motors"]["FR"]["encoder_valid"] = True
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 422


def test_websocket_and_origin_policy(rig):
    client, _ = rig
    with client.websocket_connect("/ws/telemetry", headers={"origin": "http://testserver"}) as ws:
        frame = ws.receive_json()
        assert frame["status"]["device_online"] is False
        assert frame["imu"]["ax"] is None
    assert client.post("/api/stop", headers={"Origin": "https://untrusted.example"}).status_code == 403
    assert client.post("/api/stop", headers={"Origin": "http://testserver"}).status_code == 200
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect("/ws/telemetry", headers={"origin": "https://untrusted.example"}):
            pass


def test_reject_public_clients_and_missing_secret():
    with pytest.raises(ValueError):
        Settings(device_token="")
    with TestClient(create_app(Settings(device_token=TOKEN)), client=("203.0.113.9", 123)) as client:
        assert client.get("/api/status").status_code == 403
