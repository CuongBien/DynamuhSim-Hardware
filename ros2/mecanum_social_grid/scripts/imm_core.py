"""IMM of constant velocity (CV) and coordinated turn (CT) for walking people. NumPy only.

State: x, y, vx, vy and turn rate, in odom. The turn rate decays towards zero over turn_time_constant_s. CV has no
turn rate: that slot stays zero, and mixing into CT keeps CT's own value, so CV never pulls a turn rate to zero.

Every person of the tracker has one state. It is created by their first measurement, updated only by measurements
the tracker reports as real, and dropped when the tracker drops the ID. Forecasts read it and never change it.

All arrays start with the person axis, then the model axis: mu (n, 2), x (n, 2, 5), p (n, 2, 5, 5).
"""

import dataclasses
from dataclasses import dataclass

import numpy as np
from stgcnn_core import IMM, STEP_NS, Model

CV, CT = 0, 1
STEP_S = STEP_NS * 1e-9


@dataclass(frozen=True)
class Config:
    """config/imm.yaml. No default here, so the file always shows what runs."""

    raw_std_m: float
    fused_covariance_scale: float
    cv_accel_psd: float
    ct_accel_psd: float
    turn_rate_std_radps: float
    turn_time_constant_s: float
    cv_mean_time_s: float
    ct_mean_time_s: float
    init_ct_probability: float
    init_velocity_std_mps: float
    max_speed_mps: float
    max_turn_rate_radps: float
    max_gap_s: float
    min_probability: float

    @classmethod
    def load(cls, values):
        if not isinstance(values, dict):
            raise ValueError("The IMM config must map parameter names to numbers")
        names = {f.name for f in dataclasses.fields(cls)}
        if wrong := names ^ set(values):
            raise ValueError(f"Missing or unknown IMM parameters: {', '.join(sorted(map(str, wrong)))}")
        for name, value in values.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not (np.isfinite(value) and value > 0):
                raise ValueError(f"{name} must be a positive number")
        if values["init_ct_probability"] >= 1 or values["min_probability"] >= .5:
            raise ValueError("init_ct_probability must be below 1 and min_probability below 0.5")
        return cls(**{name: float(value) for name, value in values.items()})


@dataclass
class State:
    stamp: int  # ns of the last measurement
    mu: np.ndarray
    x: np.ndarray
    p: np.ndarray


def turn_terms(angle):
    """sin(a)/a, (1 - cos(a))/a and their derivatives by a. Exact limits at zero, no division by a small angle."""
    a = np.asarray(angle, float)
    sine, cosine = np.sinc(a / np.pi), a / 2 * np.sinc(a / (2 * np.pi))**2
    small = np.abs(a) < 1e-2
    safe = np.where(small, 1.0, a)
    d_sine = np.where(small, -a / 3 + a**3 / 30, (np.cos(a) - sine) / safe)
    d_cosine = np.where(small, .5 - a**2 / 8 + a**4 / 144, (np.sin(a) - cosine) / safe)
    return sine, cosine, d_sine, d_cosine


def symmetric(p):
    return (p + p.swapaxes(-1, -2)) / 2


def combine(weights, x, p):
    """Mean and covariance of a mixture along axis 1. The covariance includes the spread of the means."""
    mean = np.einsum("nm,nmi->ni", weights, x)
    d = x - mean[:, None]
    return mean, symmetric(np.einsum("nm,nmij->nij", weights, p + d[..., :, None] * d[..., None, :]))


class Imm(Model):
    profile = IMM
    stateful = True
    tolerance = .25  # self-test, against the true walk: eight points do not settle the filter

    def __init__(self, config):
        self.config = config
        self.states = {}
        self.tracker = None
        self.probability = self.turn_rate = self.covariance = None  # of the last forecast, one row per person

    # Filter

    def switching(self, dt):
        """Model transition matrices of a two-state Markov process, so any dt and any split of it agree."""
        leave = np.array([1 / self.config.cv_mean_time_s, 1 / self.config.ct_mean_time_s])
        moved = (1 - np.exp(-leave.sum() * dt)) / leave.sum()
        out = np.outer(moved, leave)  # probability of having left CV, CT
        return np.stack([np.stack([1 - out[:, 0], out[:, 0]], -1), np.stack([out[:, 1], 1 - out[:, 1]], -1)], 1)

    def turn(self, x, dt):
        """Coordinated turn over dt and its Jacobian. A turn rate of zero gives the constant velocity motion."""
        vx, vy, rate = x[:, 2], x[:, 3], x[:, 4]
        angle = rate * dt
        s, c, ds, dc = turn_terms(angle)
        sin, cos = np.sin(angle), np.cos(angle)
        decay = np.exp(-dt / self.config.turn_time_constant_s)
        f = np.zeros((len(x), 5, 5))
        f[:, 0, 0] = f[:, 1, 1] = 1
        f[:, 0, 2] = f[:, 1, 3] = dt * s
        f[:, 1, 2], f[:, 0, 3] = dt * c, -dt * c
        f[:, 2, 2] = f[:, 3, 3] = cos
        f[:, 3, 2], f[:, 2, 3] = sin, -sin
        out = np.einsum("nij,nj->ni", f, x)
        out[:, 4] = decay * rate
        f[:, 0, 4] = dt**2 * (ds * vx - dc * vy)
        f[:, 1, 4] = dt**2 * (dc * vx + ds * vy)
        f[:, 2, 4] = dt * (-sin * vx - cos * vy)
        f[:, 3, 4] = dt * (cos * vx - sin * vy)
        f[:, 4, 4] = decay
        return out, f

    def limit(self, x):
        speed = np.linalg.norm(x[..., 2:4], axis=-1, keepdims=True)
        x[..., 2:4] *= np.minimum(1, self.config.max_speed_mps / np.maximum(speed, 1e-9))
        x[..., 4] = np.clip(x[..., 4], -self.config.max_turn_rate_radps, self.config.max_turn_rate_radps)
        return x

    def mix(self, mu, x, p, dt):
        """Probabilities after dt, and for each model the state it starts from given where the person may have been."""
        joint = mu[:, :, None] * self.switching(dt)
        after = joint.sum(1)
        weights = joint / after[:, None]
        starts, covariances = np.empty_like(x), np.empty_like(p)
        for model in (CV, CT):
            xs, ps = x.copy(), p.copy()
            if model == CV:
                xs[:, CT, 4] = ps[:, CT, 4, :] = ps[:, CT, :, 4] = 0
            else:
                xs[:, CV, 4], ps[:, CV, 4, 4] = x[:, CT, 4], p[:, CT, 4, 4]
            starts[:, model], covariances[:, model] = combine(weights[:, :, model], xs, ps)
        return after, starts, covariances

    def step(self, mu, x, p, dt):
        mu, x, p = self.mix(mu, x, p, dt)
        cfg, n = self.config, len(x)
        f = np.zeros((n, 2, 5, 5))
        f[:, CV, range(4), range(4)] = 1
        f[:, CV, 0, 2] = f[:, CV, 1, 3] = dt
        moved = np.empty_like(x)
        moved[:, CV] = np.einsum("nij,nj->ni", f[:, CV], x[:, CV])
        moved[:, CT], f[:, CT] = self.turn(x[:, CT], dt)
        # White acceleration, integrated: the same total for one long step as for several short ones.
        q = np.zeros((n, 2, 5, 5))
        for model, psd in ((CV, cfg.cv_accel_psd), (CT, cfg.ct_accel_psd)):
            for a in (0, 1):
                q[:, model, a, a] = psd * dt**3 / 3
                q[:, model, a, a + 2] = q[:, model, a + 2, a] = psd * dt**2 / 2
                q[:, model, a + 2, a + 2] = psd * dt
        q[:, CT, 4, 4] = cfg.turn_rate_std_radps**2 * -np.expm1(-2 * dt / cfg.turn_time_constant_s)
        return mu, self.limit(moved), symmetric(f @ p @ f.swapaxes(-1, -2) + q)

    def advance(self, mu, x, p, dt):
        """Predict without a measurement, in steps of at most 0.1 s. dt has one value per person."""
        dt = np.asarray(dt, float)
        steps = np.maximum(1, np.ceil(dt / STEP_S - 1e-6))
        mu, x, p = mu.copy(), x.copy(), p.copy()
        for done in range(int(steps.max())):
            # Everyone has their own number of steps, so nobody's result depends on who else is there.
            rows = steps > done
            mu[rows], x[rows], p[rows] = self.step(mu[rows], x[rows], p[rows], (dt / steps)[rows])
        return mu, x, p

    def update(self, mu, x, p, z, r):
        """Position measurements z (n, 2) with covariance r (n, 2, 2)."""
        innovation = z[:, None] - x[..., :2]
        s = p[..., :2, :2] + r[:, None]
        gain = np.linalg.solve(s, p[..., :2, :]).swapaxes(-1, -2)
        x = self.limit(x + np.einsum("nmij,nmj->nmi", gain, innovation))
        keep = np.broadcast_to(np.eye(5), p.shape).copy()
        keep[..., :2] -= gain
        # Joseph form: a sum of two non-negative matrices, whatever the rounding of the gain.
        p = symmetric(keep @ p @ keep.swapaxes(-1, -2) + gain @ r[:, None] @ gain.swapaxes(-1, -2))
        distance = np.einsum("nmi,nmi->nm", innovation, np.linalg.solve(s, innovation[..., None])[..., 0])
        score = np.log(mu) - .5 * (distance + np.linalg.slogdet(s)[1])
        mu = np.exp(score - score.max(1, keepdims=True))
        mu = np.maximum(mu / mu.sum(1, keepdims=True), self.config.min_probability)
        return mu / mu.sum(1, keepdims=True), x, p

    def start(self, z, r):
        """Belief after a single measurement: position known, velocity and turn rate not."""
        cfg, n = self.config, len(z)
        mu = np.tile([1 - cfg.init_ct_probability, cfg.init_ct_probability], (n, 1))
        x, p = np.zeros((n, 2, 5)), np.zeros((n, 2, 5, 5))
        x[..., :2] = z[:, None]
        p[..., :2, :2] = r[:, None]
        p[..., 2, 2] = p[..., 3, 3] = cfg.init_velocity_std_mps**2
        p[:, CT, 4, 4] = cfg.turn_rate_std_radps**2
        return mu, x, p

    def noise(self, r, filtered=False):
        """Covariance to use for one measurement. filtered: it already went through the fusion's EKF."""
        r = np.full((2, 2), np.nan) if r is None else np.asarray(r, float)
        if not np.isfinite(r).all() or np.linalg.eigvalsh(symmetric(r))[0] <= 0:
            r = np.eye(2) * self.config.raw_std_m**2
        return symmetric(r) * (self.config.fused_covariance_scale if filtered else 1.0)

    # State of each person

    def batch(self, keys):
        rows = [self.states[key] for key in keys]
        return tuple(np.stack([getattr(row, name) for row in rows]) for name in ("mu", "x", "p"))

    def observe(self, tracker):
        """Take the frame's real measurements from the tracker and follow the IDs it still keeps.

        IDs belong to one tracker. A new one starts counting again, so it never inherits a state.
        """
        states = self.states if tracker is self.tracker else {}
        states = {key: state for key, state in states.items() if key in tracker.known}
        new, seen = [], []
        for key, stamp, xy, r in tracker.measurements:
            xy = np.asarray(xy, float)
            if xy.shape != (2,) or not np.isfinite(xy).all():
                raise ValueError("Invalid IMM measurement")
            state = states.get(key)
            if state is not None and stamp <= state.stamp:
                raise ValueError("IMM measurement is not newer than the state")
            late = state is None or stamp - state.stamp > self.config.max_gap_s * 1e9 + 1e4
            (new if late else seen).append((key, stamp, xy, self.noise(r, tracker.filtered)))
        # Nothing has changed up to here, so a refused frame leaves every state as it was.
        self.states, self.tracker = states, tracker
        for rows, known in ((new, False), (seen, True)):
            if not rows:
                continue
            keys, stamps, z, r = zip(*rows)
            z, r = np.array(z), np.array(r)
            if known:
                dt = [(stamp - states[key].stamp) * 1e-9 for key, stamp in zip(keys, stamps)]
                result = self.update(*self.advance(*self.batch(keys), dt), z, r)
            else:
                result = self.start(z, r)
            for key, stamp, mu, x, p in zip(keys, stamps, *result):
                states[key] = State(stamp, mu, x, p)

    # Forecasts

    def rollout(self, mu, x, p):
        """Probability-weighted mean at 12 points 0.1 s apart, with its covariance."""
        self.probability = mu
        self.turn_rate = mu[:, CT] * x[:, CT, 4]
        futures, covariances = [], []
        for _ in range(self.profile.predicted):
            mu, x, p = self.step(mu, x, p, np.full(len(x), STEP_S))
            mean, covariance = combine(mu, x[..., :2], p[..., :2, :2])
            futures.append(mean)
            covariances.append(covariance)
        self.covariance = np.stack(covariances, 1)
        return np.stack(futures, 1).astype(np.float32)

    def people(self, keys, histories, t):
        """N x 12 x 2 from the states of these people at t ns (one value or one per person). histories is not used."""
        if missing := [key for key in keys if key not in self.states]:
            raise ValueError(f"No IMM state for {', '.join(missing)}")
        dt = (np.broadcast_to(np.asarray(t, np.int64), len(keys)) - [self.states[key].stamp for key in keys]) * 1e-9
        if (dt < 0).any():
            raise ValueError("IMM forecast is older than the state")
        return self.rollout(*self.advance(*self.batch(keys), dt))

    def __call__(self, history):
        """Common interface: filter eight points 0.1 s apart from scratch, without touching any state."""
        h = np.asarray(history, float)
        if h.ndim != 3 or h.shape[1:] != (8, 2) or not len(h) or not np.isfinite(h).all():
            raise ValueError("Invalid IMM history")
        r = np.tile(self.noise(None), (len(h), 1, 1))
        belief = self.start(h[:, 0], r)
        for k in range(1, 8):
            belief = self.update(*self.advance(*belief, np.full(len(h), STEP_S)), h[:, k], r)
        return self.rollout(*belief)

    def diagnostics(self, i):
        c = self.covariance[i]
        return {"model_probability": {"cv": round(float(self.probability[i, CV]), 6),
                                      "ct": round(float(self.probability[i, CT]), 6)},
                "turn_rate": round(float(self.turn_rate[i]), 4),
                "covariance": np.round(np.stack([c[:, 0, 0], c[:, 0, 1], c[:, 1, 1]], 1), 6).tolist()}
