from uuid import uuid4

from server.tests.test_gateway import AUTH, move_body, poll, report, rig


def test_authenticated_telemetry_is_last_seen_but_not_permission_to_move(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    command = client.post("/api/move", json=move_body(client)).json()
    clock.advance(0.8)
    assert client.post("/api/device/telemetry", json=report(session), headers=AUTH).status_code == 200
    status = client.get("/api/status").json()
    assert status["device_online"] is True
    assert status["last_seen_age_ms"] == 0
    assert status["last_poll_age_ms"] >= 799
    assert status["requested_command"]["direction"] == "STOP"
    assert status["requested_command"]["control_epoch"] != command["control_epoch"]
    assert client.post("/api/move", json=move_body(client)).status_code == 503
    clock.advance(1.5)
    assert client.get("/api/status").json()["device_online"] is True
    clock.advance(0.6)
    assert client.get("/api/status").json()["device_online"] is False


def test_retry_same_session_does_not_clear_telemetry_or_repeat_stop_handshake(rig):
    client, clock = rig
    session = uuid4()
    initial = poll(client, session).json()
    assert client.post("/api/device/telemetry", json=report(session), headers=AUTH).status_code == 200
    clock.advance(0.35) # A valid ACK delayed past the old 200-ms firmware budget.
    again = poll(client, session).json()
    assert again["seq"] == initial["seq"]
    assert again["control_epoch"] == initial["control_epoch"]
    assert again["direction"] == "STOP"
    assert client.get("/api/status").json()["telemetry_age_ms"] is not None


def test_bad_auth_invalid_and_duplicate_telemetry_do_not_touch_last_seen(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    body = report(session)
    client.post("/api/device/telemetry", json=body, headers=AUTH)
    clock.advance(0.6)
    assert client.get("/api/device/command", params={"device_session": str(session)},
                      headers={"Authorization": "Bearer wrong"}).status_code == 401
    assert client.post("/api/device/telemetry", json=body, headers=AUTH).status_code == 409
    assert client.post("/api/device/telemetry", json={"device_session": str(session)}, headers=AUTH).status_code == 422
    assert client.get("/api/status").json()["last_seen_age_ms"] >= 599
    clock.advance(1.5)
    assert client.get("/api/status").json()["device_online"] is False


def test_exact_device_command_and_ack_contract(rig):
    client, _ = rig
    session = uuid4()
    response = poll(client, session)
    assert int(response.headers["content-length"]) == len(response.content)
    assert set(response.json()) == {"server_id", "control_epoch", "seq", "direction", "speed", "valid_for_ms"}
    assert type(response.json()["seq"]) is int
    ack = client.post("/api/device/telemetry", json=report(session), headers=AUTH)
    assert ack.status_code == 200 and ack.json() == {"ok": True}
    assert int(ack.headers["content-length"]) == len(ack.content)
    assert int(ack.headers["x-server-duration-ms"]) >= 0


def test_recovery_stop_preserves_session_cache_and_sequence_but_revokes_old_hold(rig):
    client, _ = rig
    session = uuid4(); poll(client, session)
    body = move_body(client)
    assert client.post("/api/move", json=body).status_code == 200
    # Model an accepted telemetry packet whose ACK was lost on the LAN.
    payload = report(session, telemetry_seq=7)
    assert client.post("/api/device/telemetry", json=payload, headers=AUTH).status_code == 200
    recovery = client.get("/api/device/command", params={
        "device_session": str(session), "require_stop": "true"}, headers=AUTH)
    assert recovery.status_code == 200
    assert recovery.json()["direction"] == "STOP"
    assert recovery.json()["control_epoch"] != body["control_epoch"]
    status = client.get("/api/status").json()
    assert status["ip"] == payload["ip"] and status["telemetry_fresh"] is True
    assert client.post("/api/move", json=body | {"client_seq": 2}).status_code == 409
    assert client.post("/api/device/telemetry", json=payload, headers=AUTH).status_code == 409
    assert client.post("/api/device/telemetry", json=payload | {"telemetry_seq": 8}, headers=AUTH).status_code == 200
    # Once recovery is accepted, ordinary polling must not keep changing epochs.
    assert poll(client, session).json() == recovery.json()
    assert client.post("/api/move", json=move_body(client)).status_code == 200


def test_lost_recovery_reply_can_be_retried_without_restoring_old_motion(rig):
    client, _ = rig
    session = uuid4(); poll(client, session)
    old_hold = move_body(client)
    client.post("/api/move", json=old_hold)
    for _ in range(2):
        response = client.get("/api/device/command", params={
            "device_session": str(session), "require_stop": "true"}, headers=AUTH)
        assert response.json()["direction"] == "STOP" and response.json()["valid_for_ms"] == 0
    assert client.post("/api/move", json=old_hold | {"client_seq": 2}).status_code == 409


def test_recovery_flag_requires_device_auth(rig):
    client, _ = rig
    session = uuid4(); poll(client, session)
    client.post("/api/move", json=move_body(client))
    assert client.get("/api/device/command", params={
        "device_session": str(session), "require_stop": "true"}).status_code == 401
    assert poll(client, session).json()["direction"] == "FORWARD"


def test_metadata_retained_and_marked_stale_without_serving_stale_measurements(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    payload = report(session)
    client.post("/api/device/telemetry", json=payload, headers=AUTH)
    clock.advance(0.6)
    status = client.get("/api/status").json()
    assert status["device_online"] is True and status["telemetry_fresh"] is False
    assert status["ip"] == payload["ip"]
    assert status["device_uptime_ms"] == payload["uptime_ms"]
    assert status["state"] == "UNKNOWN" and status["telemetry_age_ms"] >= 599
    assert client.get("/api/imu").json()["az"] is None
    assert client.get("/api/motors").json()["FL"]["commanded_speed"] is None
    clock.advance(1.5)
    status = client.get("/api/status").json()
    assert status["device_online"] is False and status["ip"] is None
    assert status["state"] == "UNKNOWN" and status["device_uptime_ms"] is None
