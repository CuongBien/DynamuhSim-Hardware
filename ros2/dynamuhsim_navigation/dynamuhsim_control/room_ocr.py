"""E11 room-sign OCR: pure logic (no ROS, no torch) so it can be unit tested.

* RoomNameFilter  - OCR text -> canonical room id (E2.104) or rejection.
* RoomVoter       - multi-frame voting per room with spatial consistency.
* geometry        - pixel + depth -> 3D, ray casting on the occupancy grid,
                    wall normal and stand-off goal in front of a sign.
"""
from dataclasses import dataclass, field
import math
import re
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np


# --------------------------------------------------------------------- names
DEFAULT_ROOM_PATTERN = r"^E2\.[0-9]{3}$"

# OCR confusions, applied only where the pattern expects a digit / a letter.
TO_DIGIT = {"O": "0", "Q": "0", "D": "0", "U": "0", "I": "1", "L": "1", "J": "1", "T": "1",
            "Z": "2", "S": "5", "B": "8", "G": "6", "A": "4"}
TO_LETTER = {"0": "O", "1": "I", "2": "Z", "3": "E", "5": "S", "6": "G", "8": "B", "4": "A"}
SEPARATORS = ".,:;-_·•'`"


@dataclass
class NameResult:
    raw: str
    room: Optional[str]          # canonical id, None when rejected
    status: str                  # exact | repaired | rejected
    reason: str = ""

    @property
    def accepted(self) -> bool:
        return self.room is not None


def _edit_distance(a: str, b: str) -> int:
    prev = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        cur = [i]
        for j, cb in enumerate(b, 1):
            cur.append(min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (ca != cb)))
        prev = cur
    return prev[-1]


class RoomNameFilter:
    """Turn raw OCR text into a valid room id.

    The structured repair assumes ids of the form <letters><digits>.<digits>
    (E2.104). It fixes confusions per position (O->0 in digit slots, 3->E in
    letter slots), restores a missing/garbled dot before the last
    `suffix_digits` digits, then checks `pattern` and the optional whitelist.
    Anything that needed a repair is reported as "repaired" so the voter can
    ask for more evidence before trusting it.
    """

    def __init__(self, pattern: str = DEFAULT_ROOM_PATTERN, allowed: Iterable[str] = (),
                 prefix_letters: int = 1, suffix_digits: int = 3, max_whitelist_distance: int = 1):
        self.pattern = re.compile(pattern)
        self.allowed = sorted({str(a).strip().upper() for a in allowed if str(a).strip()})
        self.prefix_letters = int(prefix_letters)
        self.suffix_digits = int(suffix_digits)
        self.max_whitelist_distance = int(max_whitelist_distance)

    def set_allowed(self, allowed: Iterable[str]):
        self.allowed = sorted({str(a).strip().upper() for a in allowed if str(a).strip()})

    def _structured(self, text: str) -> Tuple[Optional[str], bool]:
        """Rebuild <L><D+>.<DDD> from a cleaned uppercase string.

        Returns (candidate or None, substituted). Re-inserting the dot is not
        a substitution: STR models such as TrOCR-STR usually drop punctuation.
        """
        body = "".join(ch for ch in text if ch.isalnum())
        n_suffix, n_prefix = self.suffix_digits, self.prefix_letters
        if len(body) < n_prefix + 1 + n_suffix:
            return None, False
        letters = "".join(TO_LETTER.get(ch, ch) for ch in body[:n_prefix])
        digits = "".join(TO_DIGIT.get(ch, ch) for ch in body[n_prefix:])
        if not letters.isalpha() or not digits.isdigit():
            return None, False
        substituted = letters + digits != body
        return f"{letters}{digits[:-n_suffix]}.{digits[-n_suffix:]}", substituted

    def __call__(self, raw: str) -> NameResult:
        text = (raw or "").upper().replace(" ", "")
        for sep in SEPARATORS:
            text = text.replace(sep, ".")
        text = re.sub(r"[^A-Z0-9.]", "", text).strip(".")
        if not text:
            return NameResult(raw, None, "rejected", "empty")

        candidate, status = text, "exact"
        if not self.pattern.match(candidate):
            repaired, substituted = self._structured(candidate)
            if repaired is not None and (self.pattern.match(repaired) or self.allowed):
                # The whitelist below has the last word on non-pattern candidates.
                ok = self.pattern.match(repaired) and not substituted
                candidate, status = repaired, "exact" if ok else "repaired"
            else:
                return NameResult(raw, None, "rejected", f"'{text}' does not match the room pattern")

        if self.allowed and candidate not in self.allowed:
            best = min(self.allowed, key=lambda a: _edit_distance(a, candidate))
            distance = _edit_distance(best, candidate)
            if distance > self.max_whitelist_distance:
                return NameResult(raw, None, "rejected", f"'{candidate}' is not a known room")
            candidate, status = best, "repaired"
        return NameResult(raw, candidate, status)


# -------------------------------------------------------------------- voting
@dataclass
class Observation:
    stamp: float                 # seconds
    room: str
    status: str                  # exact | repaired
    score: float                 # detector box score x recogniser confidence
    sign_xy: Optional[Tuple[float, float]]   # sign position in map, None if unknown
    camera_xy: Tuple[float, float]           # camera position in map at the image stamp


@dataclass
class Track:
    room: str
    observations: List[Observation] = field(default_factory=list)
    confirmed: bool = False

    def weight(self) -> float:
        return sum(1.0 if o.status == "exact" else 0.5 for o in self.observations)

    def sign_xy(self) -> Optional[Tuple[float, float]]:
        pts = np.array([o.sign_xy for o in self.observations if o.sign_xy is not None])
        if not len(pts):
            return None
        return tuple(np.median(pts, axis=0))

    def camera_xy(self) -> Tuple[float, float]:
        pts = np.array([o.camera_xy for o in self.observations])
        return tuple(np.median(pts, axis=0))

    def spread(self) -> float:
        pts = np.array([o.sign_xy for o in self.observations if o.sign_xy is not None])
        if len(pts) < 2:
            return 0.0
        return float(np.max(np.linalg.norm(pts - np.median(pts, axis=0), axis=1)))


class RoomVoter:
    """Confirm a room only after consistent observations over several frames.

    A track is confirmed when its weight (exact=1, repaired=0.5) reaches
    `min_votes`, it was seen in at least `min_frames` distinct frames and the
    sign positions agree within `max_spread_m`. Observations older than
    `window_s` are forgotten. After confirmation the track is re-armed only
    once the room has not been seen for `rearm_s`.
    """

    def __init__(self, min_votes: float = 3.0, min_frames: int = 3, window_s: float = 20.0,
                 max_spread_m: float = 0.8, rearm_s: float = 30.0):
        self.min_votes = float(min_votes)
        self.min_frames = int(min_frames)
        self.window_s = float(window_s)
        self.max_spread_m = float(max_spread_m)
        self.rearm_s = float(rearm_s)
        self.tracks: Dict[str, Track] = {}

    def add(self, obs: Observation) -> Optional[Track]:
        """Add one observation; return the track when it becomes confirmed."""
        track = self.tracks.setdefault(obs.room, Track(obs.room))
        if track.confirmed:
            if obs.stamp - track.observations[-1].stamp > self.rearm_s:
                track = self.tracks[obs.room] = Track(obs.room)
            else:
                track.observations[-1] = obs  # keep "last seen" fresh, no re-confirm
                return None
        track.observations = [o for o in track.observations if obs.stamp - o.stamp <= self.window_s]
        track.observations.append(obs)
        if self._ready(track):
            track.confirmed = True
            return track
        return None

    def _ready(self, track: Track) -> bool:
        frames = {round(o.stamp, 3) for o in track.observations}
        if track.weight() < self.min_votes or len(frames) < self.min_frames:
            return False
        if track.spread() > self.max_spread_m:
            # Inconsistent positions (two doors read as the same id): keep the newest cluster.
            newest = track.observations[-1]
            if newest.sign_xy is not None:
                track.observations = [
                    o for o in track.observations
                    if o.sign_xy is None or math.dist(o.sign_xy, newest.sign_xy) <= self.max_spread_m
                ]
            return False
        return True

    def pending(self) -> Dict[str, float]:
        return {name: t.weight() for name, t in self.tracks.items() if not t.confirmed}


# ------------------------------------------------------------------ geometry
def pixel_to_ray(u: float, v: float, fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    """Unit ray in the optical frame (z forward, x right, y down)."""
    ray = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    return ray / np.linalg.norm(ray)


def depth_at_box(depth: np.ndarray, box: Sequence[float], depth_scale: float = 0.001,
                 min_m: float = 0.25, max_m: float = 8.0, min_valid: int = 8) -> Optional[float]:
    """Robust depth (m) of a text box: lower quartile of valid pixels in its inner 60%."""
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    xa, xb = int(x1 + 0.2 * w), int(math.ceil(x2 - 0.2 * w))
    ya, yb = int(y1 + 0.2 * h), int(math.ceil(y2 - 0.2 * h))
    patch = depth[max(0, ya):max(ya + 1, yb), max(0, xa):max(xa + 1, xb)]
    values = patch.astype(np.float32).ravel()
    if depth.dtype != np.float32 and depth.dtype != np.float64:
        values = values * depth_scale
    values = values[np.isfinite(values) & (values >= min_m) & (values <= max_m)]
    if values.size < min_valid:
        return None
    return float(np.percentile(values, 25))


@dataclass
class GridInfo:
    """Minimal occupancy grid view (row-major, origin = cell (0,0) corner, no rotation)."""
    data: np.ndarray       # int8 (h, w): -1 unknown, 0..100
    resolution: float
    origin_x: float
    origin_y: float

    def cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        i = int(math.floor((x - self.origin_x) / self.resolution))
        j = int(math.floor((y - self.origin_y) / self.resolution))
        if 0 <= i < self.data.shape[1] and 0 <= j < self.data.shape[0]:
            return i, j
        return None

    def value(self, x: float, y: float) -> int:
        c = self.cell(x, y)
        return -1 if c is None else int(self.data[c[1], c[0]])

    def center(self, i: int, j: int) -> Tuple[float, float]:
        return (self.origin_x + (i + 0.5) * self.resolution, self.origin_y + (j + 0.5) * self.resolution)


def raycast_wall(grid: GridInfo, start_xy, direction_xy, max_range: float = 8.0,
                 occupied: int = 65) -> Optional[Tuple[float, float]]:
    """First occupied cell along a ray in the map plane (fallback when depth is missing)."""
    d = np.asarray(direction_xy, dtype=float)
    norm = np.linalg.norm(d)
    if norm < 1e-9:
        return None
    d /= norm
    step = grid.resolution * 0.5
    for k in range(1, int(max_range / step) + 1):
        x, y = start_xy[0] + d[0] * k * step, start_xy[1] + d[1] * k * step
        c = grid.cell(x, y)
        if c is None:
            return None
        if grid.data[c[1], c[0]] >= occupied:
            return grid.center(*c)
    return None


def wall_normal(grid: GridInfo, sign_xy, toward_xy, radius: float = 0.5,
                occupied: int = 65, min_cells: int = 5) -> np.ndarray:
    """Unit normal of the wall around a sign, pointing to the side the robot saw it from.

    PCA over occupied cells within `radius`; falls back to the viewing
    direction when there are too few wall cells.
    """
    view = np.asarray(toward_xy, dtype=float) - np.asarray(sign_xy, dtype=float)
    view_norm = np.linalg.norm(view)
    view = view / view_norm if view_norm > 1e-9 else np.array([1.0, 0.0])
    r = int(math.ceil(radius / grid.resolution))
    c = grid.cell(*sign_xy)
    if c is None:
        return view
    i0, j0 = c
    pts = []
    for j in range(max(0, j0 - r), min(grid.data.shape[0], j0 + r + 1)):
        for i in range(max(0, i0 - r), min(grid.data.shape[1], i0 + r + 1)):
            if grid.data[j, i] >= occupied:
                x, y = grid.center(i, j)
                if math.hypot(x - sign_xy[0], y - sign_xy[1]) <= radius:
                    pts.append((x, y))
    if len(pts) < min_cells:
        return view
    pts = np.array(pts)
    cov = np.cov((pts - pts.mean(axis=0)).T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    if eigvals[1] < 1e-12 or eigvals[0] / eigvals[1] > 0.3:   # not line-like (corner, clutter)
        return view
    normal = eigvecs[:, 0]
    return normal if np.dot(normal, view) >= 0 else -normal


def is_free(grid: GridInfo, x: float, y: float, clearance: float, free_max: int = 25) -> bool:
    """True if every cell within `clearance` of (x, y) is known and free."""
    r = int(math.ceil(clearance / grid.resolution))
    c = grid.cell(x, y)
    if c is None:
        return False
    i0, j0 = c
    for j in range(j0 - r, j0 + r + 1):
        for i in range(i0 - r, i0 + r + 1):
            if (i - i0) ** 2 + (j - j0) ** 2 > r * r:
                continue
            if not (0 <= i < grid.data.shape[1] and 0 <= j < grid.data.shape[0]):
                return False
            value = int(grid.data[j, i])
            if value < 0 or value > free_max:
                return False
    return True


def standoff_goal(grid: Optional[GridInfo], sign_xy, camera_xy, standoff: float = 0.8,
                  clearance: float = 0.25, max_shift: float = 0.6):
    """Goal (x, y, yaw) in front of the sign, facing it, checked against the map.

    Without a grid the goal is placed along the viewing direction and
    reported as unchecked. Returns (x, y, yaw, status) with status in
    {"ok", "shifted", "unchecked", "blocked"}.
    """
    if grid is None:
        normal = np.asarray(camera_xy, float) - np.asarray(sign_xy, float)
        n = np.linalg.norm(normal)
        normal = normal / n if n > 1e-9 else np.array([1.0, 0.0])
    else:
        normal = wall_normal(grid, sign_xy, camera_xy)
    yaw = math.atan2(-normal[1], -normal[0])
    sx, sy = float(sign_xy[0]), float(sign_xy[1])
    if grid is None:
        return sx + normal[0] * standoff, sy + normal[1] * standoff, yaw, "unchecked"

    tangent = np.array([-normal[1], normal[0]])
    step = grid.resolution
    # Try the nominal goal, then slide along the normal and the wall.
    candidates = [(0.0, 0.0)]
    k = 1
    while k * step <= max_shift + 1e-9:
        for dn, dt in ((k * step, 0.0), (-k * step, 0.0), (0.0, k * step), (0.0, -k * step)):
            candidates.append((dn, dt))
        k += 1
    for dn, dt in candidates:
        if standoff + dn < clearance + grid.resolution:
            continue
        gx = sx + normal[0] * (standoff + dn) + tangent[0] * dt
        gy = sy + normal[1] * (standoff + dn) + tangent[1] * dt
        if is_free(grid, gx, gy, clearance):
            heading = math.atan2(sy - gy, sx - gx)
            return gx, gy, heading, "ok" if (dn, dt) == (0.0, 0.0) else "shifted"
    return sx + normal[0] * standoff, sy + normal[1] * standoff, yaw, "blocked"
