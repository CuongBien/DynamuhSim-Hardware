"""Full52 for the next 1.2 s, then the Gumbel Social Transformer up to 4.8 s, also for people seen only briefly.

The far networks of dual and near_far need eight positions 0.4 s apart and get made-up ones where nobody was seen. GST
reads a mask instead: two positions are enough, and steps in which somebody was covered are left out. So people are
forecast by the networks from 0.4 s after they appear, not from 0.7 s. tools/benchmark/train_gst.py trains the network
and fit_gst.py fits the constants below.
"""

import numpy as np
from stgcnn_core import FAR_BLEND, FULL52, GST, GST_NET, SAMPLES, TRACK_SIGMA, Blend, Model, Predictor, combine

STEP_S, OBSERVED = 0.4, 8
KNOTS = np.arange(13) * STEP_S
BRIEF = 4  # seen in at most this many steps: its own weights and uncertainty

# Fitted on six THÖR-MAGNI sessions the networks never saw, with the position noise of this robot's fusion. First people
# seen briefly, then the others. One value per 0.4 s step: weight of GST against constant velocity after 1.2 s,
WEIGHT = np.ones((2, 12))
# and the factor that puts 80 % of the true positions into the 80 % ellipse.
VARIANCE = np.array([[4.88, 8.38, 12.01, 4.76, 3.91, 3.52, 3.29, 3.19, 2.98, 2.83, 2.62, 2.5],
                     [4.35, 7.66, 10.73, 2.49, 1.91, 1.66, 1.54, 1.47, 1.39, 1.31, 1.26, 1.2]])


def decode(params):
    """N x 12 x 5 steps, log sigma and correlation to mean displacement and covariance, with independent steps."""
    out = np.asarray(params, float)
    sx, sy = np.exp(np.clip(out[..., 2:4], -6.0, 2.0)).transpose(2, 0, 1)
    rho = np.tanh(out[..., 4]).clip(-0.95, 0.95)
    cov = np.stack([sx**2, rho * sx * sy, rho * sx * sy, sy**2], -1).reshape(len(out), 12, 2, 2)
    return out[..., :2].cumsum(1), cov.cumsum(1)


class GstNet(Predictor):
    """The network alone."""

    architecture = "gst"

    def distribution(self, history, seen):
        """N x 8 x 2 positions 0.4 s apart in odom and N x 8 flags to mean displacements and covariances after each step.

        Everybody whose last two flags are set gets a forecast, the others zeros.
        """
        h, seen = np.asarray(history, float), np.asarray(seen, bool)
        if h.ndim != 3 or h.shape[1:] != (OBSERVED, 2) or seen.shape != h.shape[:2] or not len(h) or not np.isfinite(h[seen]).all():
            raise ValueError("Invalid GST history")
        origin = h[seen[:, -1], -1].mean(0) if seen[:, -1].any() else np.zeros(2)
        position = np.where(seen[..., None], h - origin, 0.0).transpose(1, 0, 2)[None]
        inputs = np.ascontiguousarray(position, np.float32), np.ascontiguousarray(seen.T[None], np.float32)
        out = self.net(*inputs) if self.backend == "tensorrt" else self.net.run(["params"], dict(zip(("position", "seen"), inputs)))[0]
        if out.shape != (1, 12, len(h), 5) or not np.isfinite(out).all():
            raise ValueError("Invalid GST output")
        return decode(out[0].transpose(1, 0, 2))


def later(values, age):
    """Knots of a forecast from the last measurement, age seconds ago, counted from now. The last step goes on."""
    full = np.concatenate([np.zeros_like(values[:, :1]), values], 1)
    at = (KNOTS + np.asarray(age, float)[:, None]) / STEP_S
    low = np.minimum(at.astype(int), 11)
    one, u = np.arange(len(full))[:, None], (at - low).reshape(*at.shape, *[1] * (values.ndim - 2))
    moved = full[one, low] * (1 - u) + full[one, low + 1] * u
    return moved[:, 1:] - moved[:, :1]


def join(near, near_cov, far, far_cov, velocity, seen):
    """combine() of the V4 profiles with the constants for how long somebody was seen."""
    group = np.where(np.asarray(seen).sum(1) <= BRIEF, 0, 1)
    path, cov = np.zeros((len(near), SAMPLES, 2)), np.zeros((len(near), SAMPLES, 2, 2))
    for g in (0, 1):
        use = group == g
        if use.any():
            blend = Blend(WEIGHT[g], WEIGHT[g], VARIANCE[g], FAR_BLEND.still)
            path[use], cov[use] = combine(near[use], near_cov[use], far[use], far_cov[use], velocity[use], np.zeros(use.sum(), bool), blend)
    return path, cov


class GstPredictor(Model):
    profile, blend = GST, FAR_BLEND  # blend: how far standing people may move

    def __init__(self, folder, backend=None):
        self.near, self.far = Predictor(folder / FULL52.filename, backend), GstNet(folder / GST_NET.filename, backend)
        self.backend = self.near.backend

    def people(self, histories, long, seen, velocities, age):
        """Mean paths (N, 49, 2) and covariances in odom from now on, and who stands.

        histories: 8 positions every 0.1 s until now. long, seen: 8 positions every 0.4 s until the last measurement,
        age seconds ago, and which of them were really seen.
        """
        h, velocity = np.asarray(histories, float), np.asarray(velocities, float)
        long, seen = np.array(long, float), np.array(seen, bool)
        # Known for 0.7 s, but the last measurement is old and the step before it came before the first one.
        lone = ~seen[:, -2]
        long[lone, -2], seen[lone, -2] = long[lone, -1] - velocity[lone] * STEP_S, True
        near, near_cov = self.near.distribution(h)
        far, far_cov = self.far.distribution(long, seen)
        path, cov = join(near, near_cov, later(far, age), later(far_cov, age), velocity, seen)
        held = np.linalg.norm(np.ptp(h, axis=1), axis=1) < 0.08
        path[held] = 0.0
        still = np.interp(np.arange(SAMPLES) * 0.1, KNOTS, np.r_[0.0, FAR_BLEND.still])
        cov[held] = (still**2)[:, None, None] * np.eye(2)
        return h[:, -1:] + path, cov + TRACK_SIGMA**2 * np.eye(2), held

    def __call__(self, histories, long_histories, velocities, turning):
        """Interface of DualPredictor. The node uses it for the uncertainty of somebody seen for less than 0.4 s."""
        long = np.asarray(long_histories, float)
        return self.people(histories, long, np.tile(np.arange(OBSERVED) >= OBSERVED - 2, (len(long), 1)), velocities, np.zeros(len(long)))

    def raster(self, center, paths, covs=None, *, with_mask=True):
        return self.near.raster(center, paths, covs, with_mask=with_mask)

    def close(self):
        self.near.close()
        self.far.close()
