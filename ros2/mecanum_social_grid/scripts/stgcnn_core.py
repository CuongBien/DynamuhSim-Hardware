"""Social-STGCNN inference on metric tracks in odom."""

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
    filename: str
    step_ns: int
    units_per_metre: float
    digest: str

    def status(self):
        return {"social_profile": self.name, "step_ns": self.step_ns,
                "history_s": 7 * self.step_ns / 1e9, "horizon_s": 12 * self.step_ns / 1e9}


FULL52 = Profile("full52", "stgcnn.onnx", STEP_NS, 10.0,
                 "365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced")
ETH = Profile("eth", "stgcnn_eth.onnx", 400_000_000, 1.0,
              "7feb9555f816412e6763563b4f7b747984865b566a28e87faf926c3d920ff4a5")
PROFILES = {p.name: p for p in (FULL52, ETH)}


def checked_profile(path, data):
    digest = hashlib.sha256(data).hexdigest()
    for profile in PROFILES.values():
        if path.name == profile.filename and digest == profile.digest:
            return profile
    raise ValueError(f"Unknown Social-STGCNN model or checksum mismatch: {path}")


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


class Predictor:
    def __init__(self, path, backend=None):
        data = path.read_bytes()
        self.profile = checked_profile(path, data)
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
            self.net = ort.InferenceSession(data, sess_options=options, providers=["CPUExecutionProvider"])
        else:
            raise ValueError("social backend must be tensorrt or cpu")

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
        return raster(center, paths, with_mask=with_mask)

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


def forecast(predict, ready, warm):
    paths = [np.tile(xy, (13, 1)) for xy in warm.values()]
    tracks = []
    if ready:
        histories = np.asarray(list(ready.values()), np.float32)
        futures = predict(histories)
        for key, h, future in zip(ready, histories, futures, strict=True):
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
                    "history": h.tolist(),
                    "nn": future.tolist(),
                }
            )
    return paths, tracks
