"""Observed histories: association with a constant-velocity Kalman filter, or the fusion's own identities."""

from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist
from stgcnn_core import MAX_TRACKS, STEP_NS

# Association uses camera timestamps, independent of the network's history stride.
MAX_GAP_NS = 500_000_000
# The fusion publishes stamps through double seconds, so one measurement returns up to a microsecond off.
SAME_NS = 10_000
# Slower people are treated as standing, faster ones as a bad match.
MIN_SPEED, MAX_SPEED = 0.12, 3.0


# RGB-D noise model and gates of the fusion: camera_* in dynamuhsim_perception/config/dynamic_perception.yaml.
CAMERA = {"lateral_std_base_m": 0.03, "lateral_std_per_m": 0.015, "depth_std_base_m": 0.03,
          "depth_std_quad_coeff": 0.012, "min_depth_m": 0.25, "max_depth_m": 8.0,
          "chi2_gate": 18.42, "max_assoc_dist_m": 0.85}


def camera_noise(offset):
    """XY covariance in odom of an RGB-D person at this offset from the robot. Depth error follows the ray."""
    distance = np.linalg.norm(offset)
    depth = np.clip(distance, CAMERA["min_depth_m"], CAMERA["max_depth_m"])
    along = CAMERA["depth_std_base_m"] + CAMERA["depth_std_quad_coeff"] * depth**2
    across = CAMERA["lateral_std_base_m"] + CAMERA["lateral_std_per_m"] * depth
    ray = offset / distance if distance > 1e-6 else np.array([1.0, 0.0])
    return across**2 * np.eye(2) + (along**2 - across**2) * np.outer(ray, ray)


def assign(a, b, gate):
    """Maximum cardinality within gate (one value or one per pair), then minimum sum of XY distances."""
    if not len(a) or not len(b):
        return []
    distances = cdist(a, b)
    gate = np.broadcast_to(gate, distances.shape)
    cost = np.where(distances <= gate, distances, gate.max() * (min(distances.shape) + 1))
    i, j = linear_sum_assignment(cost)
    return [(int(u), int(v)) for u, v in zip(i, j) if distances[u, v] <= gate[u, v]]


class Track:
    def __init__(self, t, xy, r=None):
        self.state = np.r_[xy, 0.0, 0.0]
        self.cov = np.diag([0.05**2, 0.05**2, 1.0, 1.0])
        if r is not None:
            self.cov[:2, :2] = r
        self.samples = deque([(t, xy)], maxlen=100)

    def advance(self, t):
        dt = (t - self.samples[-1][0]) * 1e-9
        f = np.eye(4)
        f[:2, 2:] = np.eye(2) * dt
        g = np.vstack([np.eye(2) * dt**2 / 2, np.eye(2) * dt])
        return f @ self.state, f @ self.cov @ f.T + 2.0**2 * g @ g.T

    def update(self, t, xy, r=None):
        x, p = self.advance(t)
        if r is None:
            r = np.eye(2) * 0.05**2
        k = np.linalg.solve(p[:2, :2] + r, p[:2, :]).T
        self.state = x + k @ (xy - x[:2])
        a = np.eye(4)
        a[:, :2] -= k
        self.cov = a @ p @ a.T + k @ r @ k.T
        self.samples.append((t, xy))

    def history(self, t, step_ns):
        return resample(self.samples, t, step_ns)

    def long_history(self, t, xy, step_ns):
        """Eight samples ending at xy. The part before the first observation is extended backwards.

        On the ETH/UCY scenes this costs no accuracy from 0.8 s of real history on, so a person
        does not have to be watched for 2.8 s before the long forecast starts.
        """
        return extended([*(s for s in self.samples if s[0] != t), (t, xy)], step_ns)

    def coast(self, t, step_ns):
        """Extend a fully observed history to t through a detection gap. Never stores the guess."""
        last, xy = self.samples[-1]
        observed = resample(self.samples, last, step_ns)
        if observed is None:
            return None
        v = self.state[2:]
        speed = np.linalg.norm(v)
        if np.linalg.norm(np.ptp(observed, axis=0)) < 0.08 or not 0.12 <= speed <= 3.0:
            v = np.zeros(2)
        return resample([*self.samples, (t, xy + v * (t - last) * 1e-9)], t, step_ns)


def partly_seen(samples, step_ns, count=8, hole_ns=300_000_000):
    """Positions step_ns apart ending at the last sample, and which of them were seen.

    A step counts as seen between two samples at most hole_ns apart, one of the last two steps up to MAX_GAP_NS, because
    the velocity depends on them. Nothing is made up across a longer gap or before the first sample: those steps are NaN.
    """
    stamps = np.array([s for s, _ in samples], np.int64)
    points = np.array([p for _, p in samples], float)
    query = stamps[-1] + np.arange(1 - count, 1) * step_ns
    after = np.searchsorted(stamps, query).clip(0, len(stamps) - 1)
    before = np.maximum(after - 1, 0)
    exact = stamps[after] == query
    limit = np.where(np.arange(count) < count - 2, hole_ns, MAX_GAP_NS)
    seen = exact | ((query > stamps[before]) & (query < stamps[after]) & (stamps[after] - stamps[before] <= limit))
    span = np.maximum(stamps[after] - stamps[before], 1)
    u = np.where(exact, 1.0, (query - stamps[before]) / span)[:, None]
    result = points[before] * (1 - u) + points[after] * u
    result[~seen] = np.nan
    return result, seen


def extended(samples, step_ns):
    """Eight positions step_ns apart ending at the last sample, extended backwards at the mean velocity."""
    end = samples[-1][0]
    stamps = np.array([s for s, _ in samples], np.int64) - end
    points = np.array([p for _, p in samples], float)
    query = np.arange(-7, 1) * step_ns
    result = np.column_stack([np.interp(query, stamps, z) for z in points.T])
    missing = query < stamps[0]
    if missing.any() and stamps[0] < 0:
        velocity = (points[-1] - points[0]) / -stamps[0]
        result[missing] = points[0] + velocity * (query[missing] - stamps[0])[:, None]
    return result


def resample(samples, t, step_ns=STEP_NS):
    query = np.arange(-7, 1) * step_ns
    stamps, xy = zip(*samples)
    if stamps[0] - t > query[0] or stamps[-1] != t:
        return None
    return np.array(
        [np.interp(query, np.asarray(stamps, np.int64) - t, z) for z in zip(*xy)],
        dtype="f",
    ).T


class Tracker:
    """noise(offset from the robot) gives the XY covariance of a detection. None keeps 5 cm at any range.

    After each step, measurements lists that frame's accepted detections as (ID, ns, xy, covariance or None),
    never a predicted position, and known holds every ID still kept.
    """

    filtered = False  # the detections did not go through another filter

    def __init__(self, step_ns=STEP_NS, noise=None):
        self.step_ns = step_ns
        self.noise = noise
        self.tracks = {}
        self.time = None
        self.counter = 0
        self.coasting = 0
        self.measurements, self.known = [], set()

    def long_history(self, key, t, xy, step_ns):
        """Input of the ETH network: eight samples ending at xy, the position of this person at t."""
        return self.tracks[key].long_history(t, xy, step_ns)

    def observed(self, key):
        """Real detections of this person as (ns, xy), oldest first."""
        return self.tracks[key].samples

    def step(self, t, center, xy):
        """Match observations at the current image stamp (integer ns).

        Mature tracks missed by the detector coast for up to MAX_GAP_NS, so a few
        dropped frames neither erase the person nor restart the history.
        """
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        if (
            t <= 0
            or not np.isfinite(center).all()
            or not np.isfinite(xy).all()
            or (self.time is not None and t <= self.time)
        ):
            raise ValueError("Bad detection or time reversal")
        self.time = t
        order = np.argsort(np.linalg.norm(xy - center, axis=1), kind="stable")
        xy = xy[order[:MAX_TRACKS]]
        self.tracks = {
            k: v for k, v in self.tracks.items() if t - v.samples[-1][0] <= MAX_GAP_NS
        }
        ids = list(self.tracks)
        estimates = [v.advance(t)[0][:2] for v in self.tracks.values()]
        gate, slack = 0.36, np.full(len(xy), 0.09)
        noise = [None] * len(xy)
        if self.noise is not None and len(xy):
            noise = [self.noise(p - center) for p in xy]
            # Both the prediction and the detection carry this noise. Range alone widens the gate: a new track
            # with unknown velocity must not reach for the person beside it. Chi-square and cap of the fusion.
            deviation = np.sqrt(2 * np.linalg.eigvalsh(np.array(noise))[:, -1])
            gate = np.clip(np.sqrt(CAMERA["chi2_gate"]) * deviation, 0.36, CAMERA["max_assoc_dist_m"])
            slack = np.maximum(slack, 3 * deviation)
        used, accepted = set(), []
        for i, j in assign(estimates, xy, gate):
            track = self.tracks[ids[i]]
            pt, prev = track.samples[-1]
            if np.linalg.norm(xy[j] - prev) <= slack[j] + 3.0 * (t - pt) * 1e-9:
                track.update(t, xy[j], noise[j])
                accepted.append((ids[i], t, xy[j], noise[j]))
                used.add(j)
        for j, p in enumerate(xy):
            if j not in used:
                self.counter += 1
                self.tracks[str(self.counter)] = Track(t, p, noise[j])
                accepted.append((str(self.counter), t, p, noise[j]))
        self.measurements, self.known = accepted, set(self.tracks)
        histories, warm = {}, {}
        for k, v in self.tracks.items():
            h = v.history(t, self.step_ns)
            if h is not None:
                histories[k] = h
            elif v.samples[-1][0] == t:
                warm[k] = v.samples[-1][1]
        # The network and message hold MAX_TRACKS people. Observed ones come first.
        missed = {k: v.coast(t, self.step_ns) for k, v in self.tracks.items() if v.samples[-1][0] != t}
        missed = sorted(((k, h) for k, h in missed.items() if h is not None),
                        key=lambda row: np.linalg.norm(row[1][-1] - center))
        missed = missed[:MAX_TRACKS - len(histories) - len(warm)]
        self.coasting = len(missed)
        histories.update(missed)
        return histories, warm


@dataclass(frozen=True)
class FusedPerson:
    """One person as published by the fusion: position and velocity predicted to the message stamp."""

    id: int
    xy: tuple
    velocity: tuple
    covariance: tuple  # row-major 4x4 of [x, y, vx, vy]
    tracking_state: int
    lidar_stamp: int | None  # ns of the last real measurement, None if this sensor never saw them
    camera_stamp: int | None

    @property
    def measured(self):
        return max((s for s in (self.lidar_stamp, self.camera_stamp) if s is not None), default=None)

    def velocity_std(self):
        """Standard deviation in m/s along the least certain direction. inf when the fusion gave none."""
        a, b, c, d = (self.covariance[i] for i in (10, 11, 14, 15))
        if not np.isfinite([a, b, c, d]).all() or a <= 0 or d <= 0:
            return np.inf
        return float(np.sqrt((a + d) / 2 + np.hypot((a - d) / 2, (b + c) / 2)))

    def start_velocity(self, max_std):
        """Velocity to forecast with before a full history exists, or None if it is not reliable."""
        std, speed = self.velocity_std(), np.hypot(*self.velocity)
        if not (std <= max_std and speed <= MAX_SPEED):  # also rejects NaN
            return None
        # A speed within its own deviation is what a standing person looks like.
        return np.zeros(2) if speed < max(MIN_SPEED, std) else np.array(self.velocity, dtype=float)


    def spread(self, seconds):
        """Covariance of the position after each of these times at constant velocity, or None if the fusion's
        is not a valid covariance."""
        p = np.reshape(self.covariance, (4, 4)).astype(float)
        p = (p + p.T) / 2
        if not np.isfinite(p).all() or np.linalg.eigvalsh(p)[0] < -1e-9:
            return None
        t = np.asarray(seconds, float)[:, None, None]
        cross = p[:2, 2:] + p[2:, :2]
        return p[:2, :2] + t * cross + t**2 * p[2:, 2:]


class FusedHistories:
    """Histories under the fusion's IDs. The fusion alone associates and predicts people.

    A person exists here only while the fusion reports them, for at most MAX_GAP_NS after their
    last LiDAR or camera measurement. Samples are stored at measurement time, never from a prediction.
    measurements and known are those of Tracker, for the samples stored in the last step.
    """

    coasting = 0  # nothing is extrapolated here
    filtered = True  # positions and covariances come out of the fusion's EKF

    def __init__(self, step_ns=STEP_NS):
        self.step_ns = step_ns
        self.samples = {}
        self.time = None
        self.measurements, self.known = [], set()

    def long_history(self, key, t, xy, step_ns):
        """Input of the ETH network: real measurements only, ending at the last one, at most MAX_GAP_NS before t.

        xy is where the fusion predicts the person at t, so it is left out. The forecast uses this network
        only for the displacement after 1.2 s, never for the position it starts from.
        """
        return extended(self.samples[key], step_ns)

    def observed(self, key):
        """Real measurements of this person as (ns, xy), oldest first."""
        return self.samples[key]

    def step(self, t, center, people):
        if t <= 0 or not np.isfinite(center).all() or (self.time is not None and t <= self.time):
            raise ValueError("Bad detection or time reversal")
        self.time = t
        present, accepted = {}, []
        for person in people:
            stamp = person.measured
            if stamp is None or t - stamp > MAX_GAP_NS + SAME_NS:
                continue
            key, xy = str(person.id), np.asarray(person.xy, dtype=float)
            stamp = t if t - stamp < SAME_NS else stamp
            rows = self.samples.setdefault(key, deque(maxlen=100))
            if rows and stamp - rows[-1][0] > MAX_GAP_NS:
                rows.clear()  # do not interpolate across a long absence
            if not rows or stamp > rows[-1][0] + SAME_NS:
                # The fusion moved the estimate at constant velocity since the measurement. Undo that.
                velocity = np.asarray(person.velocity, dtype=float)
                back = velocity * (t - stamp) * 1e-9 if np.isfinite(velocity).all() else 0.0
                rows.append((stamp, xy - back))
                accepted.append((key, stamp, xy - back, np.reshape(person.covariance, (4, 4))[:2, :2]))
            present[key] = xy
        self.samples = {k: v for k, v in self.samples.items() if t - v[-1][0] <= MAX_GAP_NS + SAME_NS}
        self.measurements, self.known = accepted, set(self.samples)
        histories, warm = {}, {}
        for key in sorted(present, key=lambda k: np.linalg.norm(present[k] - center))[:MAX_TRACKS]:
            rows, xy = self.samples[key], present[key]
            # End at the position reported for t. It is not a sample unless it was measured at t.
            h = resample(rows if rows[-1][0] == t else [*rows, (t, xy)], t, self.step_ns)
            if h is None:
                warm[key] = xy
            else:
                histories[key] = h
        return histories, warm


def recent_motion(history):
    """Fit observed Full52 positions in odom. React to turns without differencing two noisy frames."""
    h = np.asarray(history, dtype=float)
    if h.shape != (8, 2) or not np.isfinite(h).all():
        raise ValueError("Expected eight finite Full52 observations")

    def slope(points):
        times = (np.arange(len(points)) - (len(points) - 1) / 2) * 0.1
        return times @ points / (times @ times)

    short, previous = slope(h[-5:]), slope(h[:4])
    turning = bool(np.linalg.norm(short - previous) > 0.30)
    velocity = short if turning else slope(h)
    speed = np.linalg.norm(velocity)
    # Suppress jitter, stopped tracks and implausible extrapolation after a bad match.
    if (speed < 0.12 or speed > 3.0 or np.linalg.norm(np.ptp(h, axis=0)) < 0.08
            or np.linalg.norm(np.ptp(h[-5:], axis=0)) < 0.06):
        velocity = np.zeros(2)
    return velocity, turning
