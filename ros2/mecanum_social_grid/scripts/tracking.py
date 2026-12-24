"""Constant-velocity Kalman filter for association and short coasting. Stored samples are observations only."""

from collections import deque

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist
from stgcnn_core import MAX_TRACKS, STEP_NS

# Association uses camera timestamps, independent of the network's history stride.
MAX_GAP_NS = 500_000_000


def assign(a, b, gate):
    """Maximum cardinality within gate, then minimum sum of XY distances."""
    if not len(a) or not len(b):
        return []
    distances = cdist(a, b)
    cost = np.where(distances <= gate, distances, gate * (min(distances.shape) + 1))
    i, j = linear_sum_assignment(cost)
    return [(int(u), int(v)) for u, v in zip(i, j) if distances[u, v] <= gate]


class Track:
    def __init__(self, t, xy):
        self.state = np.r_[xy, 0.0, 0.0]
        self.cov = np.diag([0.05**2, 0.05**2, 1.0, 1.0])
        self.samples = deque([(t, xy)], maxlen=100)

    def advance(self, t):
        dt = (t - self.samples[-1][0]) * 1e-9
        f = np.eye(4)
        f[:2, 2:] = np.eye(2) * dt
        g = np.vstack([np.eye(2) * dt**2 / 2, np.eye(2) * dt])
        return f @ self.state, f @ self.cov @ f.T + 2.0**2 * g @ g.T

    def update(self, t, xy):
        x, p = self.advance(t)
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
        samples = list(self.samples)
        if samples[-1][0] != t:
            samples.append((t, xy))
        stamps = np.array([s for s, _ in samples], np.int64) - t
        points = np.array([p for _, p in samples], float)
        points[-1] = xy
        query = np.arange(-7, 1) * step_ns
        result = np.column_stack([np.interp(query, stamps, z) for z in points.T])
        missing = query < stamps[0]
        if missing.any() and stamps[0] < 0:
            velocity = (points[-1] - points[0]) / -stamps[0]
            result[missing] = points[0] + velocity * (query[missing] - stamps[0])[:, None]
        return result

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
    def __init__(self, step_ns=STEP_NS):
        self.step_ns = step_ns
        self.tracks = {}
        self.time = None
        self.counter = 0
        self.coasting = 0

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
        used = set()
        for i, j in assign(estimates, xy, 0.36):
            track = self.tracks[ids[i]]
            pt, prev = track.samples[-1]
            if np.linalg.norm(xy[j] - prev) <= 0.09 + 3.0 * (t - pt) * 1e-9:
                track.update(t, xy[j])
                used.add(j)
        for j, p in enumerate(xy):
            if j not in used:
                self.counter += 1
                self.tracks[str(self.counter)] = Track(t, p)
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
