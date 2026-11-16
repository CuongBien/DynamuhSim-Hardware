"""Launch an isolated local gateway, emulate a device, then shut it down.

No robot address, hardware connection or real sensor samples are used.
Run from project root: python -m server.tests.smoke_server
"""
import json
import os
import secrets
import subprocess
import sys
import time
from uuid import uuid4

import httpx
from websockets.sync.client import connect


def main():
    token = secrets.token_urlsafe(32)
    port = 18080
    base = f"http://127.0.0.1:{port}"
    process = subprocess.Popen(
        [sys.executable, "-m", "uvicorn", "server.main:create_app", "--factory",
         "--host", "127.0.0.1", "--port", str(port), "--workers", "1", "--no-proxy-headers"],
        env=os.environ | {"DYNAMUHSIM_DEVICE_TOKEN": token,
                          "DYNAMUHSIM_TRUSTED_NETWORKS": "127.0.0.0/8"},
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    try:
        with httpx.Client(base_url=base, trust_env=False, timeout=2) as client:
            for _ in range(50):
                if process.poll() is not None:
                    raise RuntimeError("Isolated server failed to start; ensure port 18080 is free")
                try:
                    if client.get("/api/health").status_code == 200:
                        break
                except httpx.TransportError:
                    pass
                time.sleep(0.1)
            else:
                raise RuntimeError("Server startup timeout")
            assert '/static/app.js' in client.get("/").text
            assert client.get("/static/style.css").status_code == 200
            auth = {"Authorization": "Bearer " + token}
            session = str(uuid4())
            params = {"device_session": session}
            stopped = client.get("/api/device/command", params=params, headers=auth).json()
            assert stopped["direction"] == "STOP"
            response = client.post("/api/move", json={
                "direction": "ROTATE_LEFT", "speed": 10, "control_epoch": stopped["control_epoch"],
                "hold_id": str(uuid4()), "client_seq": 1,
            })
            assert response.status_code == 200
            moving = client.get("/api/device/command", params=params, headers=auth).json()
            assert moving["direction"] == "ROTATE_LEFT" and moving["valid_for_ms"] > 0
            time.sleep(0.35)
            expired = client.get("/api/device/command", params=params, headers=auth).json()
            assert expired["direction"] == "STOP" and expired["valid_for_ms"] == 0
            with connect(f"ws://127.0.0.1:{port}/ws/telemetry", origin=base, open_timeout=2) as socket:
                frame = json.loads(socket.recv(timeout=2))
                assert frame["imu"]["ax"] is None and frame["motors"]["FL"]["rpm"] is None
            assert client.post("/api/stop").status_code == 200
        print("PASS: real local Uvicorn HTTP/static/command TTL/WebSocket; no hardware accessed")
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


if __name__ == "__main__":
    main()
