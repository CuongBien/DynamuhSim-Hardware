from email.parser import BytesParser
from email.policy import default
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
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
                          640, 480, "room_webcam", (1.0, 2.0, 1.5708), "e2.yaml",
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


def test_outbox_tied_timestamps_use_capture_id(tmp_path):
    box = Outbox(str(tmp_path))
    for letter, timestamp in [("c", 2), ("b", 2), ("d", 1)]:
        box.put(JPEG, metadata(letter * 32))
        path = box.pending / (letter * 32 + ".json")
        os.utime(path, (timestamp, timestamp))
    assert [p.stem for p in box.items()] == [letter * 32 for letter in "dbc"]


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
    assert tracker.update([("g4", 3, 150.0), ("g4", 5, 150.0)]) == []   # canceled


def test_nearest_room_and_token(tmp_path, monkeypatch):
    rooms = {"E2.104": {"x": 1.0, "y": 2.0, "yaw": 0}, "E2.105": {"x": 4.0, "y": 2.0, "yaw": 0}}
    assert nearest_room(rooms, 1.2, 2.0, 1.0) == {"name": "E2.104", "distance_m": 0.2}
    assert nearest_room(rooms, 2.5, 5.0, 1.0) is None
    token_file = tmp_path / "token"
    token_file.write_text(TOKEN + "\n")
    monkeypatch.setenv("PBL6_ROOM_CAPTURE_TOKEN", "env-token")
    assert load_token(str(token_file)) == TOKEN
    assert load_token(str(tmp_path / "missing")) == "env-token"


def test_room_to_webcam_upload_over_ros(tmp_path, monkeypatch, server):
    """Exercise actual Jazzy TF, room markers, action status QoS and HTTP, without motors."""
    import time

    import cv2
    import numpy as np
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionServer
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String

    from scripts import goal_snapshot_node, room_marker_node
    from dynamuhsim_control.semantic_map import SemanticMap

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF")
    monkeypatch.setenv("PBL6_ROOM_CAPTURE_TOKEN", TOKEN)
    path = tmp_path / "floor_rooms.yaml"
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "map", "base_footprint"
    tf.transform.translation.x = 1.25
    tf.transform.rotation.w = 1.0
    rclpy.init(args=["--ros-args", "-p", f"rooms_file:={path}"], domain_id=178)
    try:
        editor = room_marker_node.RoomMarkerNode()
        tf.header.stamp = editor.get_clock().now().to_msg()
        editor.tf_buffer.set_transform(tf, "test")
        editor.execute({"op": "mark", "room": "E2.104"})
        assert SemanticMap.load(str(path)).get("E2.104").x == 1.25
        with pytest.raises(RuntimeError, match="disabled"):
            editor.execute({"op": "goto", "room": "E2.104"})
        editor.destroy_node()
    finally:
        rclpy.try_shutdown()

    photos, events, goals = [], [], []
    jpeg = cv2.imencode(".jpg", np.zeros((24, 32, 3), np.uint8))[1].tobytes()

    def webcam(name, quality, timeout):
        photos.append(name)
        if len(photos) == 1:
            raise RuntimeError("webcam not plugged in yet")
        return time.time_ns(), 32, 24, jpeg

    def execute(goal):
        goals.append(goal)
        if len(goals) == 1:
            goal.abort()
        else:
            goal.succeed()
        return NavigateToPose.Result()

    def wait_for(condition):
        deadline = time.monotonic() + 5
        while not condition() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert condition()

    monkeypatch.setattr(goal_snapshot_node, "capture_webcam", webcam)
    config = Path(__file__).resolve().parents[1] / "config/goal_snapshot.yaml"
    action = "/test_rooms/navigate"
    rclpy.init(args=[
        "--ros-args", "--params-file", str(config), "-p", f"rooms_file:={path}", "-p", "mode:=navigate",
        "-p", f"navigate_action:={action}", "-p", f"status_topic:={action}/_action/status",
        "-p", f"outbox_dir:={tmp_path}", "-p", f"token_file:={tmp_path}/unused",
        "-p", "settle_s:=0.0", "-p", f"upload_url:={server['url']}",
    ], domain_id=178)
    executor = SingleThreadedExecutor()
    try:
        mock_nav = Node("test_navigation")
        nav_server = ActionServer(mock_nav, NavigateToPose, action, execute)
        mock_nav.create_subscription(String, "/goal_snapshot/events", lambda m: events.append(json.loads(m.data)), 10)
        rooms = room_marker_node.RoomMarkerNode()
        snapshot = goal_snapshot_node.GoalSnapshotNode()
        snapshot.tf_buffer.set_transform_static(tf, "test")
        for node in (mock_nav, rooms, snapshot):
            executor.add_node(node)
        wait_for(lambda: snapshot.rooms and rooms.navigator.client.server_is_ready()
                 and snapshot.events.get_subscription_count() > 0)
        assert not any("/camera/" in sub.topic_name for sub in snapshot.subscriptions)
        with pytest.raises(RuntimeError, match="read-only"):
            rooms.execute({"op": "delete", "room": "E2.104"})
        for _ in range(3):
            rooms.execute({"op": "goto", "room": "E2.104"})
            wait_for(lambda: rooms.navigator.room is None)
        wait_for(lambda: len(events) == 2)
        assert [e["status"] for e in events] == ["failed", "uploaded"]
        assert photos == ["Wed Camera: Wed Camera"] * 2
        assert len(server["requests"]) == 1
        request = server["requests"][0]
        assert request["parts"]["image"].get_content() == jpeg
        meta = json.loads(request["parts"]["metadata"].get_content())
        assert meta["goal_id"] == bytes(goals[-1].goal_id.uuid).hex() == request["headers"]["Idempotency-Key"]
        assert meta["expected_room"]["name"] == "E2.104" and meta["map"] == "floor.yaml"
        assert meta["image"]["frame_id"] == "room_webcam"
        assert goals[-1].request.pose.pose.position.x == 1.25
        assert not snapshot.outbox.items()
        nav_server.destroy()
    finally:
        for node in executor.get_nodes():
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()
