from email.parser import BytesParser
from email.policy import default
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dynamuhsim_control.goal_snapshot import (  # noqa: E402
    GoalTracker, Outbox, build_metadata, encode_multipart, load_token, nearest_room,
    upload_with_retry,
)

TOKEN = "t" * 40
JPEG = b"\xff\xd8fake-jpeg\xff\xd9"


def metadata(cid="a" * 32):
    return build_metadata(cid, "nav_goal_succeeded", cid, "PBL6-01", 1797745000.25, 1797744999.0,
                          640, 480, "camera_color_optical_frame", (1.0, 2.0, 1.5708), "e2.yaml",
                          {"name": "E2.104", "distance_m": 0.1})


@pytest.fixture
def server():
    state = {"codes": [], "requests": []}

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = self.rfile.read(int(self.headers["Content-Length"]))
            msg = BytesParser(policy=default).parsebytes(
                b"Content-Type: " + self.headers["Content-Type"].encode() + b"\r\n\r\n" + body)
            parts = {p.get_param("name", header="content-disposition"): p for p in msg.iter_parts()}
            state["requests"].append({"headers": dict(self.headers), "parts": parts})
            code = state["codes"].pop(0) if state["codes"] else 202
            self.send_response(code)
            self.end_headers()
            self.wfile.write(b'{"status":"queued"}')

        def log_message(self, *args):
            pass

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    state["url"] = f"http://127.0.0.1:{httpd.server_address[1]}/api/robot/room-captures"
    yield state
    httpd.shutdown()


def test_metadata_contract():
    m = metadata()
    assert m["schema_version"] == 1 and m["trigger"] == "nav_goal_succeeded"
    assert m["captured_at"] == "2026-12-20T05:36:40.250Z"
    assert m["robot_pose"] == {"frame_id": "map", "x": 1.0, "y": 2.0, "yaw": 1.5708}
    assert m["image"]["encoding"] == "jpeg"
    body, ctype = encode_multipart(JPEG, m)
    assert ctype.startswith("multipart/form-data; boundary=") and JPEG in body


def test_upload_sends_multipart_auth_and_idempotency(server):
    result = upload_with_retry(server["url"], TOKEN, JPEG, metadata(), sleep=lambda s: None)
    assert result.ok and result.status == 202
    req = server["requests"][0]
    assert req["headers"]["Authorization"] == f"Bearer {TOKEN}"
    assert req["headers"]["Idempotency-Key"] == "a" * 32
    assert req["parts"]["image"].get_content() == JPEG
    assert req["parts"]["image"].get_content_type() == "image/jpeg"
    assert json.loads(req["parts"]["metadata"].get_content())["expected_room"]["name"] == "E2.104"


def test_upload_retries_and_classifies_errors(server):
    server["codes"] = [503, 500, 202]
    assert upload_with_retry(server["url"], TOKEN, JPEG, metadata(), attempts=3, sleep=lambda s: None).ok
    server["codes"] = [409]
    assert upload_with_retry(server["url"], TOKEN, JPEG, metadata(), sleep=lambda s: None).ok   # duplicate
    server["codes"] = [401]
    r = upload_with_retry(server["url"], TOKEN, JPEG, metadata(), attempts=3, sleep=lambda s: None)
    assert not r.ok and not r.retryable and r.status == 401 and len(server["requests"]) == 5
    r = upload_with_retry("http://127.0.0.1:9/x", TOKEN, JPEG, metadata(), attempts=2,
                          timeout_s=1, sleep=lambda s: None)
    assert not r.ok and r.retryable and r.status is None


def test_outbox_round_trip(tmp_path):
    box = Outbox(str(tmp_path))
    box.put(JPEG, metadata("b" * 32))
    box.put(JPEG, metadata("c" * 32))
    items = box.items()
    assert [p.stem for p in items] == ["b" * 32, "c" * 32]
    jpeg, meta = box.load(items[0])
    assert jpeg == JPEG and meta["capture_id"] == "b" * 32
    box.done(items[0])
    box.fail(items[1])
    assert box.items() == [] and (tmp_path / "failed" / ("c" * 32 + ".jpg")).exists()


def test_goal_tracker_ignores_stale_and_triggers_once():
    tracker = GoalTracker(start_time_s=100.0)
    assert tracker.update([("old", 4, 50.0)]) == []           # finished before start (latched)
    assert tracker.update([("g1", 2, 120.0)]) == []           # executing
    assert tracker.update([("g1", 4, 120.0)]) == ["g1"]
    assert tracker.update([("g1", 4, 120.0)]) == []           # only once
    assert tracker.update([("g2", 4, 130.0)]) == ["g2"]       # accepted after start, active state missed
    assert tracker.update([("g3", 2, 140.0), ("g3", 6, 140.0)]) == []   # aborted


def test_nearest_room_and_token(tmp_path, monkeypatch):
    rooms = {"E2.104": {"x": 1.0, "y": 2.0, "yaw": 0}, "E2.105": {"x": 4.0, "y": 2.0, "yaw": 0}}
    assert nearest_room(rooms, 1.2, 2.0, 1.0) == {"name": "E2.104", "distance_m": 0.2}
    assert nearest_room(rooms, 2.5, 5.0, 1.0) is None
    token_file = tmp_path / "token"
    token_file.write_text(TOKEN + "\n")
    monkeypatch.setenv("PBL6_ROOM_CAPTURE_TOKEN", "env-token")
    assert load_token(str(token_file)) == TOKEN
    assert load_token(str(tmp_path / "missing")) == "env-token"
