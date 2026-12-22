"""Goal snapshot upload: one RGB photo per successful Nav2 goal -> web server.

Pure Python (stdlib only), no ROS, so it is unit tested and the HTTP contract
lives in one place. Room recognition itself runs on the web server.

HTTP contract (schema_version 1)
--------------------------------
POST <upload_url>                      e.g. http://<PC_LAN_IP>:8000/api/robot/room-captures
Authorization: Bearer <token>          token >= 32 chars, shared with the server
Idempotency-Key: <capture_id>          retries of one capture reuse the same key
Content-Type: multipart/form-data
  image     file part "capture.jpg", image/jpeg
  metadata  JSON text, see build_metadata()

2xx (or 409 duplicate) = stored. 408/429/5xx/network errors are retried, then
kept in the outbox and re-sent later. Other 4xx are permanent (moved to failed/).
"""
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time
from typing import Callable, Dict, List, Optional, Tuple
import urllib.error
import urllib.request
import uuid

SCHEMA_VERSION = 1
MIN_TOKEN_LENGTH = 32
RETRYABLE_STATUS = {408, 425, 429}


def iso_utc(seconds: float) -> str:
    return datetime.fromtimestamp(seconds, tz=timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def nearest_room(rooms: Dict[str, dict], x: float, y: float, max_distance: float) -> Optional[dict]:
    """Closest semantic room goal to the robot, as a hint for the server (not ground truth)."""
    best = None
    for name, pose in (rooms or {}).items():
        try:
            d = math.hypot(float(pose["x"]) - x, float(pose["y"]) - y)
        except (KeyError, TypeError, ValueError):
            continue
        if d <= max_distance and (best is None or d < best["distance_m"]):
            best = {"name": str(name), "distance_m": round(d, 3)}
    return best


def build_metadata(capture_id: str, trigger: str, goal_id: Optional[str], robot_name: str,
                   image_stamp_s: float, goal_succeeded_s: Optional[float], width: int, height: int,
                   frame_id: str, robot_pose: Optional[Tuple[float, float, float]], map_name: str,
                   expected_room: Optional[dict]) -> dict:
    return {
        "schema_version": SCHEMA_VERSION,
        "capture_id": capture_id,
        "trigger": trigger,                       # "nav_goal_succeeded" | "manual"
        "goal_id": goal_id,                       # Nav2 goal UUID as 32 hex chars, None for manual
        "robot_name": robot_name,
        "captured_at": iso_utc(image_stamp_s),    # camera image stamp (robot clock, UTC)
        "goal_succeeded_at": iso_utc(goal_succeeded_s) if goal_succeeded_s else None,
        "image": {"width": int(width), "height": int(height), "encoding": "jpeg", "frame_id": frame_id},
        "robot_pose": None if robot_pose is None else {
            "frame_id": "map", "x": round(robot_pose[0], 3), "y": round(robot_pose[1], 3),
            "yaw": round(robot_pose[2], 4)},
        "map": map_name or None,
        "expected_room": expected_room,           # nearest marked room within tolerance, may be None
    }


def encode_multipart(jpeg: bytes, metadata: dict) -> Tuple[bytes, str]:
    boundary = "----dynamuhsim" + uuid.uuid4().hex
    meta = json.dumps(metadata, ensure_ascii=False).encode("utf-8")
    parts = [
        f"--{boundary}\r\n".encode(),
        b'Content-Disposition: form-data; name="metadata"\r\n',
        b"Content-Type: application/json; charset=utf-8\r\n\r\n",
        meta, b"\r\n",
        f"--{boundary}\r\n".encode(),
        b'Content-Disposition: form-data; name="image"; filename="capture.jpg"\r\n',
        b"Content-Type: image/jpeg\r\n\r\n",
        jpeg, b"\r\n",
        f"--{boundary}--\r\n".encode(),
    ]
    return b"".join(parts), f"multipart/form-data; boundary={boundary}"


@dataclass
class UploadResult:
    ok: bool
    retryable: bool
    status: Optional[int]
    message: str


def upload_once(url: str, token: str, jpeg: bytes, metadata: dict, timeout_s: float = 10.0,
                opener: Callable = urllib.request.urlopen) -> UploadResult:
    body, content_type = encode_multipart(jpeg, metadata)
    request = urllib.request.Request(url, data=body, method="POST", headers={
        "Content-Type": content_type,
        "Authorization": f"Bearer {token}",
        "Idempotency-Key": metadata["capture_id"],
        "User-Agent": "dynamuhsim-goal-snapshot/1",
    })
    try:
        with opener(request, timeout=timeout_s) as response:
            text = response.read(2048).decode("utf-8", "replace")
            return UploadResult(True, False, response.status, text)
    except urllib.error.HTTPError as error:
        text = error.read(2048).decode("utf-8", "replace") if error.fp else ""
        if error.code == 409:   # server already has this capture_id
            return UploadResult(True, False, 409, text)
        retryable = error.code in RETRYABLE_STATUS or error.code >= 500
        return UploadResult(False, retryable, error.code, text or error.reason)
    except (urllib.error.URLError, OSError, TimeoutError) as error:
        return UploadResult(False, True, None, str(getattr(error, "reason", error)))


def upload_with_retry(url, token, jpeg, metadata, attempts=3, backoff_s=2.0, timeout_s=10.0,
                      opener=urllib.request.urlopen, sleep=time.sleep) -> UploadResult:
    result = UploadResult(False, True, None, "not attempted")
    for attempt in range(max(1, attempts)):
        result = upload_once(url, token, jpeg, metadata, timeout_s, opener)
        if result.ok or not result.retryable:
            return result
        if attempt + 1 < attempts:
            sleep(backoff_s * (2 ** attempt))
    return result


class Outbox:
    """Captures that could not be delivered yet: <dir>/pending/<id>.jpg + .json."""

    def __init__(self, directory: str):
        self.root = Path(os.path.expanduser(directory))
        self.pending = self.root / "pending"
        self.failed = self.root / "failed"

    def _write(self, folder: Path, jpeg: bytes, metadata: dict):
        folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        stem = folder / metadata["capture_id"]
        tmp = stem.with_suffix(".json.tmp")
        stem.with_suffix(".jpg").write_bytes(jpeg)
        tmp.write_text(json.dumps(metadata, ensure_ascii=False), encoding="utf-8")
        os.replace(tmp, stem.with_suffix(".json"))   # json last = entry complete

    def put(self, jpeg: bytes, metadata: dict):
        self._write(self.pending, jpeg, metadata)

    def items(self) -> List[Path]:
        if not self.pending.is_dir():
            return []
        # Multiple queued captures can share a filesystem timestamp.
        entries = (p for p in self.pending.glob("*.json") if p.with_suffix(".jpg").exists())
        return sorted(entries, key=lambda p: (p.stat().st_mtime_ns, p.name))

    def load(self, meta_path: Path) -> Tuple[bytes, dict]:
        return meta_path.with_suffix(".jpg").read_bytes(), json.loads(meta_path.read_text(encoding="utf-8"))

    def done(self, meta_path: Path):
        meta_path.with_suffix(".jpg").unlink(missing_ok=True)
        meta_path.unlink(missing_ok=True)

    def fail(self, meta_path: Path):
        self.failed.mkdir(mode=0o700, parents=True, exist_ok=True)
        for suffix in (".jpg", ".json"):
            src = meta_path.with_suffix(suffix)
            if src.exists():
                os.replace(src, self.failed / src.name)


def load_token(token_file: str = "", env_var: str = "PBL6_ROOM_CAPTURE_TOKEN") -> str:
    """Token from a private file (preferred) or an environment variable; never a ROS parameter."""
    if token_file:
        path = Path(os.path.expanduser(token_file))
        if path.is_file():
            return path.read_text(encoding="utf-8").strip()
    return os.environ.get(env_var, "").strip()


class GoalTracker:
    """Detect the transition of a Nav2 goal to SUCCEEDED from GoalStatusArray messages.

    Goals already finished when the node started (status topic is latched) are
    ignored: a goal triggers only if it was seen active, or was accepted after
    the node started. Each goal triggers at most once.
    """
    ACTIVE = {1, 2, 3}       # ACCEPTED, EXECUTING, CANCELING
    SUCCEEDED = 4

    def __init__(self, start_time_s: float, memory: int = 256):
        self.start_time_s = start_time_s
        self.active = set()
        self.done = []
        self.memory = memory

    def update(self, statuses) -> List[str]:
        """statuses: iterable of (goal_id_hex, status_int, accepted_stamp_s). Returns new successes."""
        new = []
        for goal_id, status, accepted_s in statuses:
            if goal_id in self.done:
                continue
            if status in self.ACTIVE:
                self.active.add(goal_id)
            elif status == self.SUCCEEDED:
                if goal_id in self.active or accepted_s >= self.start_time_s:
                    new.append(goal_id)
                self._finish(goal_id)
            elif status in (5, 6):   # CANCELED, ABORTED
                self._finish(goal_id)
        return new

    def _finish(self, goal_id):
        self.active.discard(goal_id)
        self.done.append(goal_id)
        if len(self.done) > self.memory:
            self.done = self.done[-self.memory:]
