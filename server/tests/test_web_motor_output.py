"""Synthetic reports only: requested motion must never masquerade as applied PWM."""
from uuid import uuid4

from server.tests.test_gateway import AUTH, move_body, poll, report, rig


def test_move_with_unavailable_imu_preserves_reported_stop_and_applied_pwm(rig):
    client, clock = rig
    session = uuid4()
    poll(client, session)
    payload = report(session, imu={"connected": False, "valid": False},
                     stop_reason="Command STOP",
                     motors={w: {"commanded_speed": 63, "applied_pwm": 0}
                             for w in ("FL", "FR", "RL", "RR")})
    assert client.post('/api/device/telemetry', json=payload, headers=AUTH).status_code == 200
    hold = move_body(client)
    assert client.post('/api/move', json=hold).status_code == 200
    status = client.get('/api/status').json()
    assert status['requested_command']['direction'] == 'FORWARD'
    assert status['state'] == 'STOPPED'
    assert status['stop_reason'] == 'Command STOP'
    assert client.get('/api/motors').json()['FL']['applied_pwm'] == 0
    assert client.get('/api/imu').json()['ax'] is None
    # Device now confirms real signed electrical PWM; do not derive it from MOVE.
    payload.update(telemetry_seq=2, state='MOVING', stop_reason=None)
    payload['motors']['FL']['applied_pwm'] = -63
    assert client.post('/api/device/telemetry', json=payload, headers=AUTH).status_code == 200
    assert client.get('/api/status').json()['state'] == 'MOVING'
    assert client.get('/api/motors').json()['FL']['applied_pwm'] == -63
    clock.advance(0.6)
    status = client.get('/api/status').json()
    assert status['device_online'] is True  # One telemetry gap does not flicker liveness.
    assert status['state'] == 'UNKNOWN' and status['stop_reason'] is None
    assert client.get('/api/motors').json()['FL']['applied_pwm'] is None


def test_legacy_report_does_not_invent_applied_pwm_and_bad_report_cannot_renew_move(rig):
    client, clock = rig
    session = uuid4(); poll(client, session)
    payload = report(session)
    assert client.post('/api/device/telemetry', json=payload, headers=AUTH).status_code == 200
    assert client.get('/api/motors').json()['FR']['applied_pwm'] is None
    hold = move_body(client)
    client.post('/api/move', json=hold)
    payload['telemetry_seq'] = 2
    payload['motors']['FR']['applied_pwm'] = 256
    assert client.post('/api/device/telemetry', json=payload, headers=AUTH).status_code == 422
    clock.advance(0.35)
    assert poll(client, session).json()['direction'] == 'STOP'
    assert client.post('/api/move', json=hold | {'client_seq': 2}).status_code == 409
