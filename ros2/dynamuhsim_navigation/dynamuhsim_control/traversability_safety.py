"""Footprint-based ground safety policy. Coordinates are planar, in metres."""

from dataclasses import dataclass
from math import ceil, cos, floor, hypot, isfinite, sin

from .arbiter import ZERO


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def point(self, x, y):
        c, s = cos(self.yaw), sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y

    def compose(self, pose):
        return Pose(*self.point(pose.x, pose.y), self.yaw + pose.yaw)

    def relative_to(self, frame):
        inverse_rotation = Pose(0., 0., -frame.yaw)
        return Pose(
            *inverse_rotation.point(self.x - frame.x, self.y - frame.y), self.yaw - frame.yaw,
        )

    @staticmethod
    def motion(velocity, duration):
        vx, vy, wz = velocity
        angle = wz * duration
        half_angle = 0.5 * angle
        sinc = sin(half_angle) / half_angle if abs(half_angle) > 1e-8 else 1.
        return Pose(
            *Pose(0., 0., half_angle).point(vx * duration * sinc, vy * duration * sinc), angle,
        )


def _cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _convex_hull(points):
    ordered = sorted(set(points))
    sides = []
    for path in (ordered, reversed(ordered)):
        side = []
        for point in path:
            while len(side) >= 2 and _cross(side[-2], side[-1], point) <= 0:
                side.pop()
            side.append(point)
        sides.extend(side[:-1])
    return sides


def _clip(polygon, axis, bound, direction):
    if not polygon:
        return []
    result = []
    previous = polygon[-1]
    previous_in = direction * (previous[axis] - bound) >= 0
    for point in polygon:
        inside = direction * (point[axis] - bound) >= 0
        if inside != previous_in:
            fraction = (bound - previous[axis]) / (point[axis] - previous[axis])
            other = 1 - axis
            coordinate = previous[other] + fraction * (point[other] - previous[other])
            result.append((bound, coordinate) if axis == 0 else (coordinate, bound))
        if inside:
            result.append(point)
        previous, previous_in = point, inside
    return result


def _area_in_cell(polygon, x, y, size):
    for axis, bound, direction in ((0, x, 1), (0, x + size, -1), (1, y, 1), (1, y + size, -1)):
        polygon = _clip(polygon, axis, bound, direction)
    if len(polygon) < 3:
        return 0.
    # Triangulate around a vertex to avoid cancellation at large coordinates.
    return 0.5 * abs(sum(_cross(polygon[0], a, b) for a, b in zip(polygon[1:], polygon[2:])))


@dataclass(frozen=True)
class GroundGrid:
    origin: Pose
    resolution: float
    width: int
    height: int
    cells: tuple
    hazards: frozenset

    def overlaps(self, sweep, current=None):
        """Return (hazard, new unknown) in this stamped grid's coordinates."""
        x, y = zip(*sweep)
        size = self.resolution
        unknown = False
        for row in range(floor(min(y) / size), ceil(max(y) / size)):
            for col in range(floor(min(x) / size), ceil(max(x) / size)):
                if 0 <= col < self.width and 0 <= row < self.height:
                    cell = row * self.width + col
                    state = self.cells[cell] if current is not None else (
                        100 if cell in self.hazards else 0
                    )
                else:
                    state = -1
                if state == 0 or (state == -1 and (unknown or current is None)):
                    continue
                area = _area_in_cell(sweep, col * size, row * size, size)
                if area <= 1e-9:
                    continue
                if state == 100:
                    return True, unknown
                # The robot already occupies its current footprint. Only
                # newly swept unknown area can restrict entering a cell.
                unknown = area > _area_in_cell(current, col * size, row * size, size) + 1e-9
        return False, unknown


class TraversabilityPolicy:
    def __init__(self, footprint, horizon, strict, caution_scale):
        self.footprint = _convex_hull(footprint)
        if len(self.footprint) < 3 or not (
            0.1 <= horizon <= 1.5 and 0. < caution_scale < 1.
        ):
            raise ValueError("Invalid traversability footprint, horizon or caution scale")
        self.radius = max(hypot(*p) for p in self.footprint)
        self.horizon = horizon
        self.strict = strict
        self.caution_scale = caution_scale

    def _sweep(self, current_pose, velocity, duration, current):
        if velocity == ZERO:
            return current
        # Vertices follow circular arcs under a constant body twist. The
        # chord error bound inflates the samples between poses.
        segments = ceil(duration / 0.10)
        step = duration / segments
        bound = abs(velocity[2]) * (hypot(*velocity[:2]) + abs(velocity[2]) * self.radius)
        padding = bound * step * step / 8.
        points = list(current)
        for i in range(segments + 1):
            pose = current_pose.compose(Pose.motion(velocity, i * step))
            for corner in self.footprint:
                x, y = pose.point(*corner)
                points.extend((x + dx, y + dy) for dx in (-padding, padding)
                              for dy in (-padding, padding))
        return _convex_hull(points)

    def evaluate(self, command, odom, latest, retained=(), odom_age=0.):
        if odom is None:
            return "ODOMETRY_LOST", ZERO
        if latest is None:
            return "SENSOR_LOST", ZERO
        pose, measured = odom
        unknown = False
        for grid in (latest, *retained):
            relative = pose.relative_to(grid.origin)
            footprint = [relative.point(*point) for point in self.footprint]
            # Check both the requested motion and continued measured motion.
            # Start the request from the pose advanced to the present.
            present = relative.compose(Pose.motion(measured, odom_age))
            paths = (
                (relative, measured, self.horizon + odom_age),
                (present, command, self.horizon),
            )
            for start, velocity, duration in paths:
                if velocity == ZERO and start != relative:
                    continue
                sweep = self._sweep(start, velocity, duration, footprint)
                hazard, missing = grid.overlaps(sweep, footprint if grid is latest else None)
                if hazard:
                    return "EDGE_DETECTED", ZERO
                unknown |= missing
        if unknown:
            if self.strict:
                return "GROUND_UNKNOWN", ZERO
            return "CAUTION", tuple(axis * self.caution_scale for axis in command)
        return "SAFE", command


def safe_collision_reply(request, reply):
    """Accept zero or a common scale along the same SE(2) trajectory."""
    if not all(isfinite(value) for value in reply):
        return False
    if request == ZERO:
        return reply == ZERO
    largest = max(range(3), key=lambda axis: abs(request[axis]))
    scale = reply[largest] / request[largest]
    return 0. <= scale <= 1. and all(
        abs(value) <= abs(limit) and value * limit >= 0. and
        abs(value - scale * limit) <= 1e-10 * abs(request[largest])
        for limit, value in zip(request, reply)
    )


def clamp_collision_reply(limit, reply):
    """Keep the stricter speed along one cleared trajectory when SAFE/CAUTION scales change."""
    if limit == ZERO or reply == ZERO:
        return ZERO
    if safe_collision_reply(limit, reply):
        return reply
    if safe_collision_reply(reply, limit):
        return limit
    return ZERO


def compatible_motion(current, candidate, linear_tol=0.06, angular_tol=0.15):
    """Allow smooth controller twist updates in the same direction without mid-RTT zeroing."""
    if current == ZERO or candidate == ZERO:
        return current == candidate == ZERO
    tols = (linear_tol, linear_tol, angular_tol)
    zero_band = (0.02, 0.02, 0.05)
    same_side = all(
        (abs(curr) <= zb or abs(cand) <= zb or cand * curr >= -1e-6)
        and abs(cand) <= abs(curr) + tol
        and abs(cand - curr) <= tol + zb
        for curr, cand, tol, zb in zip(current, candidate, tols, zero_band)
    )
    shared = any(curr * cand > 1e-9 for curr, cand in zip(current, candidate))
    return same_side and shared


def valid_odom_covariance(pose_cov, twist_cov):
    """Allow accumulated odom-frame pose variance while rejecting invalid twist uncertainty."""
    return (
        all(isfinite(pose_cov[i]) and pose_cov[i] >= 0. for i in (0, 7, 35))
        and all(isfinite(twist_cov[i]) and 0. <= twist_cov[i] < 1000. for i in (0, 7, 35))
    )


class GroundMemory:
    """Short-lived odom-frame floor persistence and camera blind-zone bridging."""

    def __init__(self, resolution=0.06, near_blind_x=0.36, body_half_x=0.34,
                 body_half_y=0.28, min_forward_traversable=6):
        self.resolution = resolution
        self.near_blind_x = near_blind_x
        self.body_half_x = body_half_x
        self.body_half_y = body_half_y
        self.min_forward_traversable = min_forward_traversable
        self.traversable = {}

    def clear(self):
        self.traversable.clear()

    def _index(self, wx, wy):
        res = self.resolution
        return floor(wx / res), floor(wy / res)

    def _prune(self, now_sec, expiry_sec):
        cutoff = now_sec - expiry_sec
        stale = [key for key, seen_at in self.traversable.items() if seen_at < cutoff]
        for key in stale:
            del self.traversable[key]

    def update(self, grid, now_sec, expiry_sec):
        res = grid.resolution
        self.resolution = res
        self._prune(now_sec, expiry_sec)
        for row in range(grid.height):
            ly = (row + 0.5) * res
            for col in range(grid.width):
                val = grid.cells[row * grid.width + col]
                if val == -1:
                    continue
                wx, wy = grid.origin.point((col + 0.5) * res, ly)
                key = self._index(wx, wy)
                if val == 100:
                    self.traversable.pop(key, None)
                elif val == 0:
                    self.traversable[key] = now_sec

    def _forward_floor_confirmed(self, robot_pose, latest):
        res = latest.resolution
        c_rob, s_rob = cos(robot_pose.yaw), sin(robot_pose.yaw)
        count = 0
        x_min = self.near_blind_x
        x_max = self.near_blind_x + 0.48
        for row in range(latest.height):
            ly = (row + 0.5) * res
            for col in range(latest.width):
                if latest.cells[row * latest.width + col] != 0:
                    continue
                wx, wy = latest.origin.point((col + 0.5) * res, ly)
                dx, dy = wx - robot_pose.x, wy - robot_pose.y
                bx = c_rob * dx + s_rob * dy
                by = -s_rob * dx + c_rob * dy
                if x_min <= bx <= x_max and abs(by) <= 0.24:
                    count += 1
                    if count >= self.min_forward_traversable:
                        return True
        return False

    def compose(self, robot_pose, latest, hazards, now_sec, expiry_sec):
        self._prune(now_sec, expiry_sec)
        res = latest.resolution
        half_cells = 15  # 30x30 cells = 1.80m x 1.80m centered on robot in odom
        ox = (floor(robot_pose.x / res) - half_cells) * res
        oy = (floor(robot_pose.y / res) - half_cells) * res
        size = half_cells * 2
        forward_ok = self._forward_floor_confirmed(robot_pose, latest)

        c_lat, s_lat = cos(latest.origin.yaw), sin(latest.origin.yaw)
        c_rob, s_rob = cos(robot_pose.yaw), sin(robot_pose.yaw)
        cutoff = now_sec - expiry_sec

        # Map retained hazard cells into our odom index set so memory never hides a recent hazard.
        blocked_keys = set()
        for hgrid in (latest, *hazards):
            hres = hgrid.resolution
            for idx in hgrid.hazards:
                hr, hc = divmod(idx, hgrid.width)
                wx, wy = hgrid.origin.point((hc + 0.5) * hres, (hr + 0.5) * hres)
                blocked_keys.add(self._index(wx, wy))

        cells = [-1] * (size * size)
        composed_hazards = set()
        for row in range(size):
            wy = oy + (row + 0.5) * res
            for col in range(size):
                wx = ox + (col + 0.5) * res
                key = self._index(wx, wy)
                idx = row * size + col
                if key in blocked_keys:
                    cells[idx] = 100
                    composed_hazards.add(idx)
                    continue
                dlx, dly = wx - latest.origin.x, wy - latest.origin.y
                lx = c_lat * dlx + s_lat * dly
                ly = -s_lat * dlx + c_lat * dly
                lc, lr = floor(lx / res), floor(ly / res)
                val = latest.cells[lr * latest.width + lc] if (0 <= lc < latest.width and 0 <= lr < latest.height) else -1
                if val == 0:
                    cells[idx] = 0
                    continue
                seen_at = self.traversable.get(key)
                if seen_at is not None and seen_at >= cutoff:
                    cells[idx] = 0
                    continue
                if forward_ok:
                    drx, dry = wx - robot_pose.x, wy - robot_pose.y
                    bx = c_rob * drx + s_rob * dry
                    by = -s_rob * drx + c_rob * dry
                    if -self.body_half_x <= bx <= self.near_blind_x and abs(by) <= self.body_half_y:
                        cells[idx] = 0
        return GroundGrid(Pose(ox, oy, 0.), res, size, size, tuple(cells), frozenset(composed_hazards))
