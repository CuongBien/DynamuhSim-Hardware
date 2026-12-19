"""Full52 Social-STGCNN inference on E09 dynamic LiDAR tracks in odom."""

import hashlib
from collections import deque

import numpy as np

DIGEST = "365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced"
STEP_NS = 100_000_000
MAX_AGE_NS = 250_000_000
MAX_TRACKS = 12
SIZE = 120
RESOLUTION = 0.05
RADIUS = 0.30
SIGMA = 0.45
SCALE = 10.0  # decimetres, including during graph construction


def graph(history):
    """Match the training seq_to_graph for one scene of N x 8 x 2 positions."""
    h = np.asarray(history, np.float32)
    if h.ndim != 3 or h.shape[1:] != (8, 2) or not len(h) or not np.isfinite(h).all():
        raise ValueError("Invalid STGCNN history")
    v = np.diff(h, axis=1, prepend=h[:, :1]) * SCALE
    v = v.transpose(1, 0, 2)
    d = np.linalg.norm(v[:, :, None] - v[:, None, :], axis=-1)
    eye = np.eye(len(h), dtype=np.float32)
    a = eye + np.divide(1, d, out=np.zeros_like(d), where=d != 0)
    inv = 1.0 / np.sqrt(a.sum(-1))
    laplacian = eye - inv[..., :, None] * a * inv[..., None, :]
    return np.ascontiguousarray(v.transpose(2, 0, 1)[None]), laplacian


class Predictor:
    def __init__(self, path):
        import onnxruntime as ort

        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != DIGEST:
            raise ValueError(f"Full52 ONNX checksum mismatch: {path}")
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.net = ort.InferenceSession(
            data, sess_options=options, providers=["CPUExecutionProvider"]
        )

    def __call__(self, history):
        h = np.asarray(history, np.float32)
        v, lap = graph(h)
        params = self.net.run(["params"], {"v": v, "a": lap})[0]
        if params.shape != (1, 5, 12, len(h)) or not np.isfinite(params).all():
            raise ValueError("Invalid STGCNN output")
        delta = params[0, :2].transpose(2, 1, 0)
        return h[:, -1:] + delta.cumsum(axis=1) / SCALE


def observations(objects):
    """Coasted tracks are tracker predictions, never feed them back as evidence."""
    result = {}
    for obj in objects:
        if (
            obj.tracking_state != obj.TRACKING_CONFIRMED
            or obj.missed
            or obj.motion_state != obj.MOTION_DYNAMIC
        ):
            continue
        key = str(obj.id)
        xy = np.array([obj.position.x, obj.position.y])
        if key in result or not np.isfinite(xy).all():
            raise ValueError("Duplicate ID or non-finite E09 position")
        result[key] = xy
    return result


class Histories:
    def __init__(self):
        self.samples = {}
        self.last_ns = 0

    def update(self, stamp, center, points):
        if stamp <= self.last_ns or not np.isfinite(center).all():
            raise ValueError("Out-of-order stamp or invalid robot pose")
        self.last_ns = stamp
        self.samples = {
            key: q for key, q in self.samples.items() if stamp - q[-1][0] <= 2 * STEP_NS
        }
        ready, warm = {}, {}
        nearest = sorted(points, key=lambda key: np.linalg.norm(points[key] - center))
        for key in nearest[:MAX_TRACKS]:
            xy = points[key]
            q = self.samples.setdefault(key, deque(maxlen=100))
            if q:
                prev, old = q[-1]
                if np.linalg.norm(xy - old) > 0.09 + 3.0 * (stamp - prev) * 1e-9:
                    q.clear()
            q.append((stamp, xy))
            if stamp - q[0][0] < 7 * STEP_NS:
                warm[key] = xy
                continue
            # Relative integer timestamps avoid loss of precision with epoch time.
            times, samples = zip(*q)
            times = np.asarray(times, np.int64) - stamp
            query = np.arange(-7, 1) * STEP_NS
            ready[key] = np.array(
                [np.interp(query, times, z) for z in zip(*samples)], dtype="f"
            ).T
        return ready, warm


def raster(center, paths):
    """Thirteen contiguous time planes. Zero cost is not a free-space claim."""
    origin = (np.floor(center / RESOLUTION) - SIZE // 2) * RESOLUTION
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
    occupied = (d2 <= RADIUS**2).astype(np.uint8) * 100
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
