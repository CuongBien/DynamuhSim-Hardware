"""Semantic room landmarks (room name -> goal pose in the map frame).

The rooms file is independent from the occupancy map and the keepout mask:

    map: corridor_new.yaml
    frame_id: map
    rooms:
      "101": {x: 2.35, y: 1.25, yaw: 1.57}
    proposed:                      # optional, written by room OCR (E11)
      "E2.104": {x: 4.1, y: 0.9, yaw: 1.57, sign_x: 4.1, sign_y: 1.7, votes: 4.0, ...}

Only `rooms` are navigation goals. `proposed` entries wait for an operator
to confirm them (they then move to `rooms`) or reject them.

This module has no ROS dependency so it can be unit tested and reused by the
launch files, the marker node and the CLI tools.
"""
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import tempfile
from typing import Dict, Optional

import yaml


COMMAND_TOPIC = "/semantic_map/command"
RESULT_TOPIC = "/semantic_map/result"
ROOMS_TOPIC = "/semantic_map/rooms"
MARKERS_TOPIC = "/semantic_map/markers"
INTERACTIVE_NAMESPACE = "/semantic_map/interactive"

ROOM_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.\-]{0,31}$")
ROOMS_SUFFIX = "_rooms.yaml"


@dataclass
class RoomPose:
    x: float
    y: float
    yaw: float

    def as_dict(self) -> dict:
        return {"x": round(self.x, 4), "y": round(self.y, 4), "yaw": round(self.yaw, 4)}


def normalize_yaw(yaw: float) -> float:
    return math.atan2(math.sin(yaw), math.cos(yaw))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw: float):
    """Return (x, y, z, w) for a rotation about Z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def validate_room_name(name) -> str:
    name = str(name).strip()
    if not ROOM_NAME_RE.match(name):
        raise ValueError(
            f"Invalid room name '{name}': use 1-32 chars of letters, digits, '_', '-', '.'"
        )
    return name


def _finite(value, key: str, room: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"Room '{room}' has an invalid {key}")
    return float(value)


def rooms_path_for_map(map_yaml: str) -> str:
    """corridor_new.yaml -> corridor_new_rooms.yaml (same directory)."""
    path = Path(os.path.expanduser(map_yaml))
    return str(path.with_name(path.stem + ROOMS_SUFFIX))


def map_name_for_rooms(rooms_file: str) -> str:
    """corridor_new_rooms.yaml -> corridor_new.yaml (basename only)."""
    name = Path(rooms_file).name
    if name.endswith(ROOMS_SUFFIX):
        return name[: -len(ROOMS_SUFFIX)] + ".yaml"
    return ""


@dataclass
class Proposal:
    pose: RoomPose
    info: dict          # sign_x, sign_y, votes, goal_status, last_seen, ... (plain scalars)

    def as_dict(self) -> dict:
        data = self.pose.as_dict()
        for key, value in self.info.items():
            data[key] = round(value, 4) if isinstance(value, float) else value
        return data


def _sort_key(name):
    return (0, int(name), name) if name.isdigit() else (1, 0, name)


class SemanticMap:
    def __init__(self, map_name: str = "", frame_id: str = "map",
                 rooms: Optional[Dict[str, RoomPose]] = None,
                 proposed: Optional[Dict[str, Proposal]] = None):
        self.map_name = map_name
        self.frame_id = frame_id
        self.rooms: Dict[str, RoomPose] = dict(rooms or {})
        self.proposed: Dict[str, Proposal] = dict(proposed or {})

    # ------------------------------------------------------------------ edit
    def set_room(self, name, x: float, y: float, yaw: float) -> str:
        name = validate_room_name(name)
        self.rooms[name] = RoomPose(
            _finite(x, "x", name), _finite(y, "y", name), normalize_yaw(_finite(yaw, "yaw", name))
        )
        return name

    def delete_room(self, name) -> bool:
        return self.rooms.pop(str(name).strip(), None) is not None

    def rename_room(self, old, new) -> str:
        old = str(old).strip()
        new = validate_room_name(new)
        if old not in self.rooms:
            raise KeyError(f"Room '{old}' does not exist")
        if new != old and new in self.rooms:
            raise ValueError(f"Room '{new}' already exists")
        self.rooms[new] = self.rooms.pop(old)
        return new

    def get(self, name) -> RoomPose:
        name = str(name).strip()
        if name not in self.rooms:
            known = ", ".join(self.sorted_names()) or "(none)"
            raise KeyError(f"Unknown room '{name}'. Known rooms: {known}")
        return self.rooms[name]

    def sorted_names(self):
        return sorted(self.rooms, key=_sort_key)

    # ------------------------------------------------------------ proposals
    def propose(self, name, x: float, y: float, yaw: float, **info) -> str:
        name = validate_room_name(name)
        pose = RoomPose(_finite(x, "x", name), _finite(y, "y", name),
                        normalize_yaw(_finite(yaw, "yaw", name)))
        clean = {}
        for key, value in info.items():
            if isinstance(value, (bool, int, str)) or value is None:
                clean[key] = value
            elif isinstance(value, float) and math.isfinite(value):
                clean[key] = value
        self.proposed[name] = Proposal(pose, clean)
        return name

    def confirm_proposal(self, name) -> str:
        name = str(name).strip()
        if name not in self.proposed:
            raise KeyError(f"No proposed room '{name}'")
        pose = self.proposed.pop(name).pose
        self.rooms[name] = pose
        return name

    def reject_proposal(self, name) -> bool:
        return self.proposed.pop(str(name).strip(), None) is not None

    def sorted_proposals(self):
        return sorted(self.proposed, key=_sort_key)

    # ------------------------------------------------------------ serialise
    def to_dict(self) -> dict:
        data = {
            "map": self.map_name,
            "frame_id": self.frame_id,
            "rooms": {name: self.rooms[name].as_dict() for name in self.sorted_names()},
        }
        if self.proposed:
            data["proposed"] = {n: self.proposed[n].as_dict() for n in self.sorted_proposals()}
        return data

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False)

    @classmethod
    def from_dict(cls, data) -> "SemanticMap":
        if data is None:
            data = {}
        if not isinstance(data, dict):
            raise ValueError("Semantic map must be a YAML mapping")
        rooms_data = data.get("rooms") or {}
        if not isinstance(rooms_data, dict):
            raise ValueError("'rooms' must be a mapping of room name -> {x, y, yaw}")
        frame_id = str(data.get("frame_id") or "map")
        semantic = cls(str(data.get("map") or ""), frame_id)
        for name, pose in rooms_data.items():
            if not isinstance(pose, dict):
                raise ValueError(f"Room '{name}' must be a mapping with x, y, yaw")
            semantic.set_room(name, pose.get("x"), pose.get("y"), pose.get("yaw", 0.0))
        proposed = data.get("proposed") or {}
        if not isinstance(proposed, dict):
            raise ValueError("'proposed' must be a mapping of room name -> {x, y, yaw, ...}")
        for name, entry in proposed.items():
            if not isinstance(entry, dict):
                raise ValueError(f"Proposed room '{name}' must be a mapping")
            extra = {k: v for k, v in entry.items() if k not in ("x", "y", "yaw")}
            semantic.propose(name, entry.get("x"), entry.get("y"), entry.get("yaw", 0.0), **extra)
        return semantic

    @classmethod
    def load(cls, path: str) -> "SemanticMap":
        text = Path(os.path.expanduser(path)).read_text(encoding="utf-8")
        return cls.from_dict(yaml.safe_load(text))

    @classmethod
    def load_or_new(cls, path: str, map_name: str = "", frame_id: str = "map") -> "SemanticMap":
        file = Path(os.path.expanduser(path))
        if file.exists() and file.stat().st_size > 0:
            semantic = cls.load(str(file))
            if map_name and not semantic.map_name:
                semantic.map_name = map_name
            return semantic
        return cls(map_name, frame_id)

    def save(self, path: str) -> str:
        """Atomic write so a crash never leaves a half-written rooms file."""
        file = Path(os.path.expanduser(path)).resolve()
        file.parent.mkdir(parents=True, exist_ok=True)
        text = yaml.safe_dump(self.to_dict(), sort_keys=False, allow_unicode=True)
        fd, tmp = tempfile.mkstemp(prefix=file.name + ".", suffix=".tmp", dir=str(file.parent))
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(text)
            os.replace(tmp, file)
        except BaseException:
            if os.path.exists(tmp):
                os.unlink(tmp)
            raise
        return str(file)


def validate_rooms_file(path: str, map_yaml: str = ""):
    """Load-check a rooms file before launch.

    Returns (absolute_path, warnings). Raises on files Nav2 goals cannot use.
    """
    file = Path(os.path.expanduser(path)).resolve(strict=True)
    semantic = SemanticMap.load(str(file))
    if semantic.frame_id != "map":
        raise ValueError(f"Rooms file frame_id must be 'map', got '{semantic.frame_id}'")
    warnings = []
    if not semantic.rooms and not semantic.proposed:
        warnings.append(f"Rooms file {file} contains no rooms")
    if semantic.proposed:
        warnings.append(f"{len(semantic.proposed)} OCR-proposed room(s) wait for confirmation: "
                        + ", ".join(semantic.sorted_proposals()))
    if map_yaml and semantic.map_name and Path(map_yaml).name != semantic.map_name:
        warnings.append(
            f"Rooms file was recorded for map '{semantic.map_name}' but navigation uses "
            f"'{Path(map_yaml).name}'"
        )
    return str(file), warnings
