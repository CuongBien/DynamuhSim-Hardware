"""Pedestrian predictors on metric tracks in odom: N x 8 x 2 observed positions to N x 12 x 2 future ones."""

import hashlib
import os
from dataclasses import dataclass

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

    @property
    def predictive(self):
        """The V3 planner reads 12 future points spaced by 100 ms, whichever model made them."""
        return (self.step_ns, self.observed, self.predicted) == (STEP_NS, 8, 12)

    def status(self):
        return {"social_profile": self.name, "model": self.model, "step_ns": self.step_ns,
                "history_s": (self.observed - 1) * self.step_ns / 1e9, "horizon_s": self.predicted * self.step_ns / 1e9}


FULL52 = Profile("full52", "stgcnn.onnx", STEP_NS, 10.0,
                 "365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced")
ETH = Profile("eth", "stgcnn_eth.onnx", 400_000_000, 1.0,
              "7feb9555f816412e6763563b4f7b747984865b566a28e87faf926c3d920ff4a5")
CV8 = Profile("cv8", None, STEP_NS, 1.0, None, model="cv")
TUTR = Profile("tutr", "tutr.onnx", STEP_NS, 1.0,
               "a73ef3e2cb5625090d8d5c0de4145ddc4bb7e489354a69d76980ea7818c0c15b", model="tutr")
IMM = Profile("imm", None, STEP_NS, 1.0, None, model="imm")
PROFILES = {p.name: p for p in (FULL52, ETH, CV8, TUTR, IMM)}


def checked_profile(path, data):
    digest = hashlib.sha256(data).hexdigest()
    for profile in PROFILES.values():
        if path.name == profile.filename and digest == profile.digest:
            return profile
    raise ValueError(f"Unknown social model or checksum mismatch: {path}")


def preview_slice(costs, step_ns):
    """Same +0.6 s RViz preview for both profiles, as interpolated by MPPI."""
    if step_ns == STEP_NS:
        return costs[6]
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

    def raster(self, center, paths, *, with_mask=True):
        return raster(center, paths, with_mask=with_mask)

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

    def __call__(self, history):
        h = np.asarray(history, np.float32)
        v, lap = graph(h, self.profile.units_per_metre)
        params = self.net(v, lap) if self.backend == "tensorrt" else self.net.run(["params"], {"v": v, "a": lap})[0]
        if params.shape != (1, 5, 12, len(h)) or not np.isfinite(params).all():
            raise ValueError("Invalid STGCNN output")
        delta = params[0, :2].transpose(2, 1, 0)
        return h[:, -1:] + delta.cumsum(axis=1) / self.profile.units_per_metre

    def raster(self, center, paths, *, with_mask=True):
        if self.backend == "tensorrt" and len(paths):
            return self.net.raster(center, paths, with_mask=with_mask)
        # An empty scene needs only a zero grid, with no GPU work.
        return super().raster(center, paths, with_mask=with_mask)

    def close(self):
        if self.backend == "tensorrt":
            self.net.close()


def raster(center, paths, *, with_mask=True):
    """Thirteen contiguous time planes. Zero cost is not a free-space claim."""
    origin = (np.floor(center / RESOLUTION) - SIZE // 2) * RESOLUTION
    if len(paths) == 0:
        empty = np.zeros((13, SIZE, SIZE), np.uint8)
        return origin, empty, empty if with_mask else None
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
