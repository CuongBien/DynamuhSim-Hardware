"""Pedestrian predictors on metric tracks in odom: N x 8 x 2 observed positions to N x 12 x 2 future ones."""

import hashlib
import os
from dataclasses import dataclass, replace

import numpy as np

STEP_NS = 100_000_000
MAX_AGE_NS = 250_000_000
MAX_TRACKS = 12
SIZE = 120
RESOLUTION = 0.05
RADIUS = 0.30
SIGMA = 0.45


@dataclass(frozen=True)
class Profile:
    name: str
    filename: str | None  # None: no weights to load
    step_ns: int
    units_per_metre: float
    digest: str | None
    model: str = "stgcnn"
    observed: int = 8
    predicted: int = 12
    track_ns: int = 0  # spacing of the tracked history, when it differs from the grid step
    horizon_ns: int = 0

    @property
    def history_ns(self):
        return self.track_ns or self.step_ns

    @property
    def joint(self):
        """Two networks, one for the near and one for the far forecast, with covariances for the V4 planner."""
        return self.horizon_ns > 0

    @property
    def predictive(self):
        """The planners read people observed and forecast every 100 ms, whichever model made the points."""
        return (self.history_ns, self.observed, self.predicted) == (STEP_NS, 8, 12)

    def status(self):
        return {"social_profile": self.name, "model": self.model, "step_ns": self.step_ns,
                "history_s": (self.observed - 1) * self.history_ns / 1e9,
                "horizon_s": (self.horizon_ns or self.predicted * self.step_ns) / 1e9}


FULL52 = Profile("full52", "stgcnn.onnx", STEP_NS, 10.0,
                 "365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced")
ETH = Profile("eth", "stgcnn_eth.onnx", 400_000_000, 1.0,
              "7feb9555f816412e6763563b4f7b747984865b566a28e87faf926c3d920ff4a5")
CV8 = Profile("cv8", None, STEP_NS, 1.0, None, model="cv")
TUTR = Profile("tutr", "tutr.onnx", STEP_NS, 1.0,
               "a73ef3e2cb5625090d8d5c0de4145ddc4bb7e489354a69d76980ea7818c0c15b", model="tutr")
# The same two networks trained further on tracks with this robot's position noise, lost frames and more turns.
FULL52_ROBUST = Profile("full52_robust", "stgcnn_robust.onnx", STEP_NS, 10.0,
                        "62f96c4a0e5ce34c42719d0423099e8d5c7ccf298cf6d94c32b922495adfa70d")
TUTR_ROBUST = Profile("tutr_robust", "tutr_robust.onnx", STEP_NS, 1.0,
                      "5df9efd6f95e0e86c98bcc5e9ed3a6d15307833efa4ac216726d7f137323adef", model="tutr")
IMM = Profile("imm", None, STEP_NS, 1.0, None, model="imm")
# Both checkpoints together: Full52 up to 1.2 s, then the authors' ETH checkpoint up to 4.8 s.
# The grid covers 2.4 s, enough for the whole 1.75 s MPPI rollout plus the observation age.
DUAL = Profile("dual", None, 200_000_000, 1.0, None, track_ns=STEP_NS, horizon_ns=4_800_000_000)
# Same two horizons, but the far network learned from THÖR-MAGNI and tracks like this robot's, see NOTICE-FAR.md.
FAR = Profile("far", "stgcnn_far.onnx", 400_000_000, 1.0, "d77c7506651e77bac12f76d675d02ee2038164928b6caf54e4d5b78815681063")
NEAR_FAR = Profile("near_far", None, 200_000_000, 1.0, None, track_ns=STEP_NS, horizon_ns=4_800_000_000)
# One diffusion network from now to 4.8 s, which draws the future of the whole group at once, see NOTICE-JMID.md.
JOINT = Profile("joint", "jmid.onnx", 400_000_000, 1.0, "52ae524832dd79f7b3c4cc075a26b9e4edbfa4ee7992efd09189ce0697d7b524", model="jmid")
JMID = Profile("jmid", None, 200_000_000, 1.0, None, track_ns=STEP_NS, horizon_ns=4_800_000_000)
# The same network and forecasts. What the planner makes of the 20 scenarios differs, see docs/JMID_RISK.md.
JMID_RISK = replace(JMID, name="jmid_risk")
PROFILES = {p.name: p for p in (DUAL, NEAR_FAR, JMID, JMID_RISK, FULL52, ETH, CV8, TUTR, IMM, FULL52_ROBUST, TUTR_ROBUST)}
SAMPLES = 49  # forecast of one person every 100 ms, 0..4.8 s

# Fitted as in tools/calibrate_dual.py on the five ETH/UCY scenes of the authors' repository, each
# scored with the checkpoint that never saw it. One value per 0.4 s step.
# Weight of the network against constant velocity in the displacement after 1.2 s.
WEIGHT_STRAIGHT = np.array([.05, .08, .10, .14, .19, .24, .27, .29, .33, .36, .38, .40])
WEIGHT_TURNING = np.array([.14, .18, .20, .23, .27, .30, .31, .32, .35, .38, .39, .42])
# The networks give one Gaussian per step. Summing them as if steps were independent is far too
# confident, so the variance is scaled until 80 % of the true positions fall in the 80 % ellipse.
VARIANCE_SCALE = np.array([3.0, 5.3, 6.8, 4.4, 4.5, 5.2, 5.9, 6.9, 7.8, 8.7, 9.3, 9.5])
STILL_SIGMA = np.array([.02, .03, .06, .09, .13, .18, .24, .30, .37, .50, .58, .67])
TRACK_SIGMA = 0.05  # tracker position noise, metres
SCENARIOS = 20  # joint futures per forecast, as in the paper
NOISE = 10  # random numbers per person and scenario
BETWEEN = np.array([np.interp(np.arange(SAMPLES) / 4, np.arange(13), row) for row in np.eye(13)]).T  # 0.4 s to 0.1 s
# Position error that remains within a scenario, the same as error and error_growth of the planner.
SCENARIO_ERROR = (0.05 + 0.006 * np.arange(SAMPLES))[:, None, None] ** 2 * np.eye(2)


@dataclass(frozen=True)
class Blend:
    """How a far network is joined to Full52. One value per 0.4 s step, as the four arrays above."""

    straight: np.ndarray
    turning: np.ndarray
    variance: np.ndarray
    still: np.ndarray


# Fitted by tools/train_far.py on six THÖR-MAGNI sessions of the train days that the network never saw, with the
# position noise of this robot's fusion. The network needs no help from the straight line there, in contrast to ETH's.
FAR_BLEND = Blend(np.ones(12), np.ones(12),
                  np.array([7.33, 10.43, 13.44, 2.29, 1.68, 1.46, 1.26, 1.17, 1.09, 1.09, 1.07, 1.20]),
                  np.array([0.04, 0.10, 0.18, 0.29, 0.42, 0.59, 0.79, 1.01, 1.23, 1.49, 1.76, 2.04]))


def checked_profile(path, data):
    digest = hashlib.sha256(data).hexdigest()
    for profile in (*PROFILES.values(), FAR, JOINT):
        if path.name == profile.filename and digest == profile.digest:
            return profile
    raise ValueError(f"Unknown social model or checksum mismatch: {path}")


def preview_slice(costs, step_ns):
    """Same +0.6 s RViz preview for both profiles, as interpolated by MPPI."""
    if step_ns == STEP_NS:
        return costs[6]
    if step_ns == DUAL.step_ns:
        return costs[3]
    return np.rint((costs[1].astype(np.float32) + costs[2]) * .5).astype(np.uint8)


def graph(history, scale=FULL52.units_per_metre):
    """Match the training seq_to_graph for one scene of N x 8 x 2 positions."""
    h = np.asarray(history, np.float32)
    if h.ndim != 3 or h.shape[1:] != (8, 2) or not len(h) or not np.isfinite(h).all():
        raise ValueError("Invalid STGCNN history")
    v = np.diff(h, axis=1, prepend=h[:, :1]) * scale
    v = v.transpose(1, 0, 2)
    d = np.linalg.norm(v[:, :, None] - v[:, None, :], axis=-1)
    eye = np.eye(len(h), dtype=np.float32)
    a = eye + np.divide(1, d, out=np.zeros_like(d), where=d != 0)
    inv = 1.0 / np.sqrt(a.sum(-1))
    laplacian = eye - inv[..., :, None] * a * inv[..., None, :]
    return np.ascontiguousarray(v.transpose(2, 0, 1)[None]), laplacian


class Model:
    """What the forecast node needs from a predictor: profile, backend, this call, raster and close."""

    profile: Profile
    backend = "cpu"
    stateful = False  # True: the node calls observe() after each tracker step and people() to forecast.
    tolerance = 1e-4  # Largest accepted distance in metres from the reference outputs of the self-test.

    def __call__(self, history):
        """N x 8 x 2 positions in odom, profile.step_ns apart, to N x 12 x 2 future positions."""
        raise NotImplementedError

    def diagnostics(self, i):
        """Extra JSON fields about person i of the last call."""
        return {}

    def raster(self, center, paths, covs=None, *, with_mask=True):
        return raster(center, paths, covs, with_mask=with_mask)

    def close(self):
        pass


class ConstantVelocity(Model):
    """CV8, the floor every learned model must beat: least-squares line through the eight observations."""

    profile = CV8

    def __init__(self):
        observed = np.arange(-7, 1.0)
        future = np.arange(1, 13.0)
        # Weight of each observation in each future point. Any step works, only equal spacing matters.
        self.weights = 1 / 8 + np.outer(future - observed.mean(), observed - observed.mean()) / 42

    def __call__(self, history):
        h = np.asarray(history, float)
        if h.ndim != 3 or h.shape[1:] != (8, 2) or not len(h) or not np.isfinite(h).all():
            raise ValueError("Invalid CV8 history")
        return np.einsum("ft,ntc->nfc", self.weights, h).astype(np.float32)


class Predictor(Model):
    """Social-STGCNN, Full52 or ETH. Other ONNX models override architecture, network and the call."""

    architecture = "stgcnn"

    def __init__(self, path, backend=None):
        data = path.read_bytes()
        self.profile = checked_profile(path, data)
        if self.profile.model != self.architecture:
            raise ValueError(f"{path} has another architecture than {self.architecture}: {self.profile.model}")
        self.backend = backend or os.environ.get("DYNAMUHSIM_SOCIAL_BACKEND", "tensorrt")
        if self.backend == "tensorrt":
            from tensorrt_backend import TensorRTEngine
            self.net = TensorRTEngine(path)
        elif self.backend == "cpu":
            import onnxruntime as ort

            options = ort.SessionOptions()
            options.intra_op_num_threads = 1
            options.inter_op_num_threads = 1
            options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
            # Do not burn a core spinning between CPU ops in explicit test mode.
            options.add_session_config_entry("session.intra_op.allow_spinning", "0")
            options.add_session_config_entry("session.inter_op.allow_spinning", "0")
            self.net = ort.InferenceSession(self.network(data), sess_options=options, providers=["CPUExecutionProvider"])
        else:
            raise ValueError("social backend must be tensorrt or cpu")

    def network(self, data):
        """ONNX graph to run on the CPU, from the checked file."""
        return data

    def params(self, history):
        """The five output channels per person and step: mean x, y, log sigma x, y and correlation."""
        h = np.asarray(history, np.float32)
        v, lap = graph(h, self.profile.units_per_metre)
        params = self.net(v, lap) if self.backend == "tensorrt" else self.net.run(["params"], {"v": v, "a": lap})[0]
        if params.shape != (1, 5, 12, len(h)) or not np.isfinite(params).all():
            raise ValueError("Invalid STGCNN output")
        return h, params[0]

    def __call__(self, history):
        h, params = self.params(history)
        delta = params[:2].transpose(2, 1, 0)
        return h[:, -1:] + delta.cumsum(axis=1) / self.profile.units_per_metre

    def distribution(self, history):
        """Mean displacement (N, 12, 2) and accumulated, still uncalibrated covariance in metres."""
        _, params = self.params(history)
        scale = self.profile.units_per_metre
        mean = params[:2].transpose(2, 1, 0).cumsum(axis=1) / scale
        # The clip only guards exp() against a corrupt output, training values are around -3..0.
        sx, sy = np.exp(np.clip(params[2:4], -8.0, 3.0)).transpose(0, 2, 1).astype(float) / scale
        rho = np.tanh(params[4]).T.clip(-0.99, 0.99)
        cov = np.stack([sx**2, rho * sx * sy, rho * sx * sy, sy**2], -1).reshape(*sx.shape, 2, 2)
        return mean.astype(float), cov.cumsum(axis=1)

    def raster(self, center, paths, covs=None, *, with_mask=True):
        if self.backend == "tensorrt" and len(paths):
            return self.net.raster(center, paths, covs, with_mask=with_mask)
        # An empty scene needs only a zero grid, with no GPU work.
        return super().raster(center, paths, covs, with_mask=with_mask)

    def close(self):
        if self.backend == "tensorrt":
            self.net.close()


class DualPredictor(Model):
    """Full52 for the next 1.2 s and a second network for the intention beyond it: ETH (dual) or FAR (near_far).

    Its call also takes the long histories and motions and returns covariances: see dual_forecast() of the node.
    """

    def __init__(self, folder, backend=None, profile=DUAL):
        self.profile, self.blend = profile, FAR_BLEND if profile is NEAR_FAR else None
        self.near = Predictor(folder / FULL52.filename, backend)
        self.far = Predictor(folder / (FAR if profile is NEAR_FAR else ETH).filename, backend)
        self.backend = self.near.backend

    def __call__(self, histories, long_histories, velocities, turning):
        """Return calibrated mean paths (N, 49, 2) and covariances (N, 49, 2, 2) in odom."""
        h = np.asarray(histories, float)
        held = np.linalg.norm(np.ptp(h, axis=1), axis=1) < 0.08
        near, near_cov = self.near.distribution(h)
        far, far_cov = self.far.distribution(long_histories)
        path, cov = combine(near, near_cov, far, far_cov, np.asarray(velocities, float), np.asarray(turning, bool), self.blend)
        path[held] = 0.0
        t = np.arange(SAMPLES) * 0.1
        still = np.interp(t, np.arange(13) * 0.4, np.r_[0.0, STILL_SIGMA if self.blend is None else self.blend.still])
        cov[held] = (still**2)[:, None, None] * np.eye(2)
        return h[:, -1:] + path, cov + TRACK_SIGMA**2 * np.eye(2), held

    def raster(self, center, paths, covs=None, *, with_mask=True):
        return self.near.raster(center, paths, covs, with_mask=with_mask)

    def close(self):
        self.near.close()
        self.far.close()


class JointNetwork(Predictor):
    """The diffusion network: positions of everybody at 100 and 400 ms steps and noise in, joint futures out."""

    architecture = "jmid"

    def __call__(self, fine, coarse, noise):
        """N x 8 x 2 twice and SCENARIOS x N x NOISE to displacements from the last position, SCENARIOS x N x 12 x 2."""
        centre = np.mean(fine, axis=(0, 1))
        values = [np.ascontiguousarray(a, np.float32) for a in (fine - centre, coarse - centre, noise)]
        if self.backend == "tensorrt":
            out = np.array(self.net(*values))  # the engine reuses its output
        else:
            out = self.net.run(["paths"], dict(zip(("fine", "coarse", "noise"), values)))[0]
        if out.shape != (SCENARIOS, len(fine), 12, 2) or not np.isfinite(out).all():
            raise ValueError("Invalid joint forecast")
        return out.astype(float)


class JointPredictor(DualPredictor):
    """social_profile jmid. Like DualPredictor, and scenarios holds the last call's SCENARIOS x N x 13 x 2 positions.

    Everybody keeps the same noise while they are tracked, so scenario k means the same from one forecast to the next
    and the plan does not jump between draws.
    """

    def __init__(self, folder, backend=None, profile=JMID):
        self.profile, self.blend = profile, FAR_BLEND
        self.near = self.far = JointNetwork(folder / JOINT.filename, backend)
        self.backend = self.near.backend
        self.noise, self.scenarios = {}, None

    def noise_of(self, key):
        """Stratified normal numbers: every scenario set covers all ways this person may go."""
        if key not in self.noise:
            if len(self.noise) >= 256:
                self.noise.clear()
            from statistics import NormalDist

            seed = int.from_bytes(hashlib.sha256(str(key).encode()).digest()[:8], "little")
            levels = np.array([NormalDist().inv_cdf((i + 0.5) / SCENARIOS) for i in range(SCENARIOS)])
            self.noise[key] = np.random.default_rng(seed).permuted(np.tile(levels, (NOISE, 1)), axis=1).T
        return self.noise[key]

    def __call__(self, histories, long_histories, velocities, turning, keys=None):
        """Return mean paths (N, 49, 2) and covariances (N, 49, 2, 2) in odom."""
        h = np.asarray(histories, float)
        keys = range(len(h)) if keys is None else keys
        held = np.linalg.norm(np.ptp(h, axis=1), axis=1) < 0.08
        ahead = self.far(h, np.asarray(long_histories, float), np.stack([self.noise_of(k) for k in keys], 1))
        ahead[:, held] -= ahead[:, held].mean(0)
        ahead = np.concatenate([np.zeros_like(ahead[:, :, :1]), ahead], 2)
        self.scenarios = h[:, -1:] + ahead
        mean = ahead.mean(0)
        apart = (BETWEEN @ (ahead - mean).transpose(1, 0, 2, 3)).transpose(0, 2, 3, 1)  # person, sample, axis, scenario
        cov = apart @ apart.swapaxes(2, 3) / (SCENARIOS - 1)
        return h[:, -1:] + BETWEEN @ mean, cov + SCENARIO_ERROR, held

    def close(self):
        self.far.close()

    def straight(self, key, mean, cov):
        """Scenarios of somebody without a history: independent of the others, around a line with this covariance."""
        return mean[::4] + np.einsum("tij,sj->sti", np.linalg.cholesky(cov[::4]), self.noise_of(key)[:, :2])


def combine(near, near_cov, far, far_cov, velocity, turning, blend=None):
    """Join displacements from the last observation: Full52 to 1.2 s, then the far network blended with velocity."""
    knots = np.arange(1, 13) * 0.4
    joined = blend or Blend(WEIGHT_STRAIGHT, WEIGHT_TURNING, VARIANCE_SCALE, STILL_SIGMA)
    weight = np.where(turning[:, None], joined.turning, joined.straight)[..., None]
    ahead = weight * far + (1.0 - weight) * velocity[:, None] * knots[:, None]
    path, cov = np.zeros((len(near), SAMPLES, 2)), np.zeros((len(near), SAMPLES, 2, 2))
    path[:, 1:13] = near
    cov[:, 1:13] = near_cov * np.interp(np.arange(1, 13) * 0.1, knots, joined.variance)[:, None, None]
    mean = near[:, -1:] + ahead[:, 3:] - ahead[:, 2:3]
    spread = (near_cov[:, -1:] + far_cov[:, 3:] - far_cov[:, 2:3]) * joined.variance[3:, None, None]
    for j in range(9):  # 0.4 s network steps to 0.1 s samples
        a, u = 12 + 4 * j, np.arange(1, 5) / 4
        path[:, a + 1:a + 5] = path[:, a:a + 1] + (mean[:, j:j + 1] - path[:, a:a + 1]) * u[:, None]
        cov[:, a + 1:a + 5] = cov[:, a:a + 1] + (spread[:, j:j + 1] - cov[:, a:a + 1]) * u[:, None, None]
    return path, cov


def spread_shapes(covs):
    """Inverse matrix and height of the personal zone averaged over the uncertain position.

    A Gaussian zone of width SIGMA seen through a Gaussian position error stays Gaussian: it
    becomes wider along the uncertain direction and lower. Without uncertainty it is unchanged.
    """
    s = np.asarray(covs, float) + SIGMA**2 * np.eye(2)
    det = s[..., 0, 0] * s[..., 1, 1] - s[..., 0, 1] ** 2
    if not np.isfinite(s).all() or (det <= 0).any():
        raise ValueError("Invalid forecast covariance")
    return np.stack([s[..., 1, 1] / det, -s[..., 0, 1] / det, s[..., 0, 0] / det,
                     SIGMA**2 / np.sqrt(det)], -1)


def raster(center, paths, covs=None, *, with_mask=True):
    """Thirteen contiguous time planes. Zero cost is not a free-space claim."""
    origin = (np.floor(center / RESOLUTION) - SIZE // 2) * RESOLUTION
    if len(paths) == 0:
        empty = np.zeros((13, SIZE, SIZE), np.uint8)
        return origin, empty, empty if with_mask else None
    if covs is not None:
        return origin, *raster_spread(origin, np.asarray(paths, float), spread_shapes(covs), with_mask)
    d2 = np.full((13, SIZE, SIZE), np.inf, np.float32)
    cols = np.arange(SIZE) + 0.5
    margin = max(RADIUS, 4 * SIGMA) / RESOLUTION + 1
    for path in paths:
        if path.shape != (13, 2) or not np.isfinite(path).all():
            raise ValueError("Invalid path")
        xy = (path - origin) / RESOLUTION
        i, j = np.clip(np.floor(xy.min(axis=0) - margin), 0, SIZE).astype(int)
        u, v = np.clip(np.ceil(xy.max(axis=0) + margin), 0, SIZE).astype(int)
        dx = ((cols[None, i:u] - xy[:, 0:1]).astype("f") * RESOLUTION)[:, None, :]
        dy = ((cols[None, j:v] - xy[:, 1:2]).astype("f") * RESOLUTION)[:, :, None]
        area = d2[:, j:v, i:u]
        np.minimum(area, dx**2 + dy**2, out=area)
    occupied = (d2 <= RADIUS**2).astype(np.uint8) * 100 if with_mask else None
    costs = np.rint(100 * np.exp(-d2 / (2 * SIGMA**2))).astype(np.uint8)
    return origin, costs, occupied


def forecast(predict, ready, warm, starts=None, t=None):
    """Paths of warm people, then of ready ones. starts maps warm IDs to a velocity. The others are held.

    t is the time in ns the forecast starts from, for models that keep a state per ID.
    """
    paths = [np.tile(xy, (13, 1)) for xy in warm.values()]
    for path, key in zip(paths, warm):
        if starts and key in starts:
            path += np.outer(np.arange(13) * STEP_NS * 1e-9, starts[key])
    tracks = []
    if ready:
        histories = np.asarray(list(ready.values()), np.float32)
        if t is not None and getattr(predict, "stateful", False) is True:
            futures = predict.people(list(ready), histories, t)
        else:
            futures = predict(histories)
        if np.shape(futures) != (len(ready), 12, 2) or not np.isfinite(futures).all():
            raise ValueError("The model must return finite N x 12 x 2 positions")
        extra = predict.diagnostics if isinstance(predict, Model) else lambda i: {}
        for i, (key, h, future) in enumerate(zip(ready, histories, futures, strict=True)):
            held = bool(np.linalg.norm(np.ptp(h, axis=0)) < 0.08)
            path = np.vstack([h[-1], future])
            if held:
                path[:] = h[-1]
            paths.append(path)
            tracks.append(
                {
                    "id": key,
                    "xy": h[-1].tolist(),
                    "held": held,
                    "forecast_source": "hold" if held else "model",
                    "history": h.tolist(),
                    "nn": future.tolist(),
                    **extra(i),
                }
            )
    return paths, tracks


def raster_spread(origin, paths, shapes, with_mask):
    """CPU reference of the uncertainty-aware CUDA kernel."""
    if paths.shape[1:] != (13, 2) or not np.isfinite(paths).all():
        raise ValueError("Invalid path")
    cells = (np.arange(SIZE) + 0.5) * RESOLUTION
    delta = paths - origin
    dx = (cells - delta[..., 0:1])[:, :, None, :]
    dy = (cells - delta[..., 1:2])[:, :, :, None]
    ixx, ixy, iyy, height = (shapes[..., i][:, :, None, None] for i in range(4))
    value = height * np.exp(-0.5 * (ixx * dx**2 + 2 * ixy * dx * dy + iyy * dy**2))
    costs = np.rint(100 * value.max(axis=0)).astype(np.uint8)
    if not with_mask:
        return costs, None
    return costs, ((dx**2 + dy**2).min(axis=0) <= RADIUS**2).astype(np.uint8) * 100
