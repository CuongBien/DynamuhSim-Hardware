"""TUTR Full52: for each person, 50 possible futures with a score. The best one is the forecast.

The packing contract (target first, up to 7 neighbours within 2 m, rotation from the newest to the oldest
target position) comes from feat/e09-rgbd-tutr-mppi and matches the training and the ONNX export.
"""

import numpy as np
from stgcnn_core import Predictor
from tutr_onnx import batched

OBS, FUT, SLOTS, MODES = 8, 12, 8, 50
NEIGHBOUR_RADIUS = 2.0
# Accepted error of the FP16 graph against FP32: any of the 50 paths in metres, any score.
# On a PC the largest was 0.0032 m and 0.025 over 300 scenes. Scores this close can still swap the chosen mode.
HALF_TOLERANCE = (.01, .1)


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


class Tutr(Predictor):
    """N x 8 x 2 to N x 12 x 2 in one batch. modes keeps the chosen index of each person for diagnostics."""

    architecture = "tutr"

    def __init__(self, path, backend=None):
        super().__init__(path, backend)
        if self.backend == "tensorrt":
            self.tolerance = HALF_TOLERANCE[0]

    def network(self, data):
        return batched(data)

    def infer(self, ped, neighbours, mask):
        """All 50 paths and scores of each person, in the target's own frame."""
        if self.backend == "tensorrt":
            return self.net(ped, neighbours, mask)
        return self.net.run(["paths", "logits"], {"ped": ped, "neighbours": neighbours, "mask": mask})

    def candidates(self, history):
        """infer() for these people, then their last positions and rotations back to odom."""
        h = np.asarray(history, np.float32)
        if h.ndim != 3 or h.shape[1:] != (OBS, 2) or not len(h) or not np.isfinite(h).all():
            raise ValueError("Invalid TUTR history")
        n = len(h)
        ped, neighbours, mask, center, rot = pack(h[[[i, *range(i), *range(i + 1, n)] for i in range(n)]])
        paths, logits = self.infer(ped, neighbours, mask)
        if (paths.shape != (n, MODES, FUT, 2) or logits.shape != (n, MODES)
                or not np.isfinite(paths).all() or not np.isfinite(logits).all()):
            raise ValueError("Invalid TUTR output")
        return paths, logits, center, rot

    def diagnostics(self, i):
        return {"mode": int(self.modes[i])}

    def __call__(self, history):
        paths, logits, center, rot = self.candidates(history)
        self.modes = logits.argmax(1)
        return paths[np.arange(len(paths)), self.modes] @ rot.transpose(0, 2, 1) + center[:, None]
