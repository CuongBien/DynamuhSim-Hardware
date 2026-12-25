"""Score and calibrate the dual forecast. Offline only, needs PyTorch and onnxruntime.

    git clone https://github.com/abduallahmohamed/Social-STGCNN.git   # commit 333d3a5
    python calibrate_dual.py Social-STGCNN

Every scene (eth, hotel, univ, zara1, zara2) is forecast by the authors' checkpoint that was trained
without it. The weights and variance scales used to score a scene come from the other four. The last
lines print the values fitted on all five. stgcnn_core.py holds the values of an earlier run with
another definition of turning: close to these, except lower turning weights in the first 2 seconds. Full52 wants 100 ms samples and
the scenes have 400 ms, so its input is interpolated: its calibration is an approximation.
"""
import argparse
import importlib.util
from pathlib import Path
import sys

import numpy as np
import torch

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
import stgcnn_core as core
from tracking import recent_motion

NAMES = ("eth", "hotel", "univ", "zara1", "zara2")
CHI80 = -2 * np.log(0.2)  # squared radius holding 80 % of a 2D Gaussian
T = np.arange(1, 13) * 0.4


def network(root, name):
    spec = importlib.util.spec_from_file_location("upstream", root / "model.py")
    upstream = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(upstream)
    net = upstream.social_stgcnn(n_stgcnn=1, n_txpcnn=5, input_feat=2, output_feat=5,
                                 seq_len=8, pred_seq_len=12, kernel_size=3)
    net.load_state_dict(torch.load(root / f"checkpoint/social-stgcnn-{name}/val_best.pth",
                                   map_location="cpu", weights_only=True))
    far = core.Predictor.__new__(core.Predictor)  # same decoding as on the robot
    far.profile, far.backend = core.ETH, "torch"

    class Session:
        def run(self, _, feed):
            with torch.no_grad():
                return [net(torch.from_numpy(feed["v"]), torch.from_numpy(feed["a"].astype("f")))[0].numpy()]

    net.eval()
    far.net = Session()
    return far


def windows(root, name, limit):
    found = []
    for path in sorted((root / "datasets" / name / "test").glob("*.txt")):
        data = np.loadtxt(path)
        frames = np.unique(data[:, 0])
        at = {t: {int(r[1]): r[2:4] for r in data[data[:, 0] == t]} for t in frames}
        for i in range(len(frames) - 19):
            window = frames[i:i + 20]
            ids = set.intersection(*(set(at[t]) for t in window))
            if 0 < len(ids) <= core.MAX_TRACKS:
                found.append(np.array([[at[t][k] for t in window] for k in sorted(ids)]))
    return found[::max(1, len(found) // limit)]


def collect(root, name, near, limit):
    far, rows = network(root, name), []
    step = 7 + np.arange(-7, 1) * 0.25
    low = np.floor(step).astype(int).clip(0, 6)
    u = (step - low)[None, :, None]
    for scene in windows(root, name, limit):
        h, future = scene[:, :8], scene[:, 8:] - scene[:, 7:8]
        fine = h[:, low] * (1 - u) + h[:, low + 1] * u
        (a, ca), (b, cb) = near.distribution(fine), far.distribution(h)
        for i in range(len(h)):
            velocity, _ = recent_motion(fine[i])
            # Turning as seen by the tracker: speed now against speed one second ago.
            turning = np.linalg.norm((h[i, -1] - h[i, -2]) / 0.4 - (h[i, -3] - h[i, -5]) / 0.8) > 0.3
            rows.append((future[i], a[i], ca[i], b[i], cb[i], velocity, turning,
                         np.linalg.norm(np.ptp(fine[i], axis=0)) < 0.08))
    return [np.array(x) for x in zip(*rows)]


def weights(sets, turn):
    top = bottom = 0
    for future, _, _, far, _, v, turning, held in sets:
        pick = (np.linalg.norm(v, axis=1) > 0.3) & (turning == turn) & ~held
        cv = v[pick, None] * T[:, None]
        x, y = far[pick] - cv, future[pick] - cv
        top, bottom = top + (x * y).sum((0, 2)) / len(x), bottom + (x * x).sum((0, 2)) / len(x)
    return np.clip(top / bottom, 0, 1)


def forecast(data):
    _, near, near_cov, far, far_cov, v, turning, _ = data
    path, cov = core.combine(near, near_cov, far, far_cov, v, turning)
    return path[:, 4::4], cov[:, 4::4]


def moving(data):
    return (np.linalg.norm(data[5], axis=1) > 0.3) & ~data[7]


def distance(data):
    path, cov = forecast(data)
    e = (data[0] - path)[moving(data)]
    return np.einsum("nki,nkij,nkj->nk", e, np.linalg.inv(cov[moving(data)]), e)


def quantile(sets, measure):
    """80 % quantile per step with every scene weighted equally."""
    values = [measure(s) for s in sets]
    w = np.concatenate([np.full(len(v), 1 / len(v)) for v in values]) / len(values)
    values = np.concatenate(values)
    order = np.argsort(values, axis=0)
    return np.array([values[o[np.searchsorted(np.cumsum(w[o]), 0.8)], j] for j, o in enumerate(order.T)])


def fit(sets):
    core.WEIGHT_STRAIGHT, core.WEIGHT_TURNING = weights(sets, False), weights(sets, True)
    core.VARIANCE_SCALE = np.ones(12)
    core.VARIANCE_SCALE = quantile(sets, distance) / CHI80


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("checkout", type=Path)
    parser.add_argument("--limit", type=int, default=1200, help="Windows per scene")
    args = parser.parse_args()
    torch.set_num_threads(2)
    near = core.Predictor(PKG / "model" / core.FULL52.filename, "cpu")
    data = {name: collect(args.checkout, name, near, args.limit) for name in NAMES}
    print("Mean error in metres of moving people, unseen scene. cv = constant velocity.")
    print("scene    n    cv@2.4 dual@2.4  cv@3.6 dual@3.6  cv@4.8 dual@4.8 | turning >30 deg: n cv@3.6 dual@3.6 "
          "| inside the 80 % ellipse @1.2 2.4 3.6 4.8")
    table = []
    for name in NAMES:
        fit([data[k] for k in NAMES if k != name])
        d, m = data[name], moving(data[name])
        error = np.linalg.norm(d[0] - forecast(d)[0], axis=-1)
        cv = np.linalg.norm(d[0] - d[5][:, None] * T[:, None], axis=-1)
        end = d[0][:, 8]
        angle = np.abs(np.arctan2(d[5][:, 0] * end[:, 1] - d[5][:, 1] * end[:, 0], (d[5] * end).sum(1)))
        turn = m & (np.degrees(angle) > 30) & (np.linalg.norm(end, axis=1) > 0.5)
        inside = (distance(d) < CHI80).mean(0)[[2, 5, 8, 11]]
        row = [x for j in (5, 8, 11) for x in (cv[m, j].mean(), error[m, j].mean())]
        row += [cv[turn, 8].mean(), error[turn, 8].mean(), *inside]
        table.append(row)
        print(f"{name:6s} {m.sum():5d} ", " ".join(f"{x:7.2f}" for x in row[:6]), f"| {turn.sum():4d}",
              " ".join(f"{x:6.2f}" for x in row[6:8]), "|", " ".join(f"{x:.2f}" for x in row[8:]))
    print("mean         ", " ".join(f"{x:7.2f}" for x in np.mean(table, 0)))
    everything = list(data.values())
    fit(everything)
    still = [d for d in everything if d[7].any()]
    sigma = np.sqrt(quantile(still, lambda d: (d[0][d[7]] ** 2).sum(-1)) / CHI80)
    for label, value in (("WEIGHT_STRAIGHT", core.WEIGHT_STRAIGHT), ("WEIGHT_TURNING", core.WEIGHT_TURNING),
                         ("VARIANCE_SCALE", core.VARIANCE_SCALE), ("STILL_SIGMA", sigma)):
        print(label, np.round(value, 2).tolist())


if __name__ == "__main__":
    main()
