"""Full52 TUTR inference on RGB-D person tracks in odom, and the 13-slice cost grid.

The packing contract (target first, up to 7 neighbours within 2 m, rotation from the
oldest to the newest target position) matches the training and ONNX export exactly.
"""

import hashlib

import numpy as np

DIGEST = "a73ef3e2cb5625090d8d5c0de4145ddc4bb7e489354a69d76980ea7818c0c15b"
STEP_NS = 100_000_000
MAX_AGE_NS = 250_000_000
MAX_TRACKS = 12
SIZE = 120
RESOLUTION = 0.05
RADIUS = 0.30
SIGMA = 0.45
OBS = 8
FUT = 12
SLOTS = 8
NEIGHBOUR_RADIUS = 2.0
MODES = 50


def pack(xy):
    """[batch, target followed by possible neighbours, 8, 2] in metres."""
    xy = np.asarray(xy, dtype=np.float32)
    if xy.ndim != 4 or xy.shape[2:] != (OBS, 2) or not np.isfinite(xy[:, 0]).all():
        raise ValueError("Invalid TUTR scene")
    b = len(xy)
    r = np.arange(b)
    # The target is always slot 0, even with duplicate coordinates.
    dist = np.linalg.norm(xy - xy[:, :1], axis=-1).mean(-1)
    dist[~np.isfinite(dist)] = np.inf
    dist[:, 0] = -1.0
    ix = np.argsort(dist, axis=1, kind="stable")[:, :SLOTS]
    count = ix.shape[1]
    p = np.zeros((b, SLOTS, OBS, 2), np.float32)
    valid = np.zeros((b, SLOTS), bool)
    valid[:, :count] = dist[r[:, None], ix] < NEIGHBOUR_RADIUS
    p[:, :count] = xy[r[:, None], ix]
    center = p[:, 0, -1].copy()
    delta = p[:, 0, 0] - center
    angle = np.arctan2(delta[:, 1], delta[:, 0])
    c, s = np.cos(angle), np.sin(angle)
    rot = np.stack([c, -s, s, c], axis=1).reshape(b, 2, 2)
    norm = (p - center[:, None, None, :]) @ rot[:, None]
    norm[~valid] = 0.0
    mask = (valid[:, :, None] & valid[:, None, :]).astype(np.float32)
    return np.ascontiguousarray(norm[:, 0]), norm, mask, center, rot


def world(traj, center, rot):
    return traj @ rot.T + center


class Predictor:
    """CPU ONNX Runtime. The exported graph has a fixed batch of one target scene."""

    def __init__(self, path):
        import onnxruntime as ort

        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != DIGEST:
            raise ValueError(f"Full52 TUTR ONNX checksum mismatch: {path}")
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.net = ort.InferenceSession(
            data, sess_options=options, providers=["CPUExecutionProvider"]
        )

    def __call__(self, history):
        """N x 8 x 2 histories -> (N x 12 x 2 most likely futures, N mode indices)."""
        h = np.asarray(history, np.float32)
        if h.ndim != 3 or h.shape[1:] != (OBS, 2) or not len(h) or not np.isfinite(h).all():
            raise ValueError("Invalid TUTR history")
        n = len(h)
        scenes = np.stack([h[[i] + [j for j in range(n) if j != i]] for i in range(n)])
        ped, neighbours, mask, centers, rot = pack(scenes)
        futures = np.empty((n, FUT, 2), np.float32)
        modes = np.empty(n, int)
        for i in range(n):
            paths, logits = self.net.run(
                ["paths", "logits"],
                {
                    "ped": ped[i : i + 1],
                    "neighbours": neighbours[i : i + 1],
                    "mask": mask[i : i + 1],
                },
            )
            if (
                paths.shape != (1, MODES, FUT, 2)
                or logits.shape != (1, MODES)
                or not np.isfinite(paths).all()
                or not np.isfinite(logits).all()
            ):
                raise ValueError("Invalid TUTR output")
            modes[i] = int(logits[0].argmax())
            futures[i] = world(paths[0, modes[i]], centers[i], rot[i])
        return futures, modes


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
    """Hold warming and nearly stationary tracks in place, keep raw output for diagnostics."""
    paths = [np.tile(xy, (13, 1)) for xy in warm.values()]
    tracks = []
    if ready:
        histories = np.asarray(list(ready.values()), np.float32)
        futures, modes = predict(histories)
        for key, h, future, mode in zip(ready, histories, futures, modes, strict=True):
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
                    "mode": int(mode),
                    "history": h.tolist(),
                    "nn": future.tolist(),
                }
            )
    return paths, tracks
