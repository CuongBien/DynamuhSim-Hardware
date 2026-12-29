"""Real GPU parity + latency benchmark, with no ROS graph or robot hardware.

check_gpu.py [profile ...]             compare TensorRT with the CPU reference, then time both
check_gpu.py --cpu-only [profile ...]  time the CPU reference on a host without a GPU
"""

import argparse
import json
from pathlib import Path
import platform
import sys
from time import perf_counter, process_time

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from ros_predictor import MODELS
from stgcnn_core import FAR, GST_NET, MAX_TRACKS, PROFILES
from tutr_core import HALF_TOLERANCE

COUNTS = (1, 4, 8, 12)


def benchmark(predict, history, repeats=200):
    for _ in range(10):
        predict(history)
    latency = []
    cpu = process_time()
    for _ in range(repeats):
        tick = perf_counter()
        predict(history)
        latency.append((perf_counter() - tick) * 1000)
    cpu_ms = (process_time() - cpu) * 1000
    p50, p95 = np.percentile(latency, (50, 95))
    return {name: round(float(value), 3) for name, value in
            (("p50_ms", p50), ("p95_ms", p95), ("wall_mean_ms", np.mean(latency)), ("cpu_mean_ms", cpu_ms / repeats))}


def people(rng, n):
    history = rng.normal(0, 0.035, (n, 8, 2)).astype(np.float32).cumsum(1)
    return history + rng.uniform(-2, 2, (n, 1, 2)).astype(np.float32)


def call(predict):
    """What reads one history. GST also wants to know what was seen of it: here the first person only in the end."""
    if predict.profile.model != "gst":
        return predict
    return lambda h: np.concatenate([z.reshape(len(h), -1) for z in predict.distribution(h, np.arange(8) >= np.where(np.arange(len(h)) == 0, 5, 0)[:, None])], 1)


def compare(profile, cpu, gpu, history):
    """Largest path and score error, and how many people got another mode. TUTR is checked on all 50 candidates."""
    if profile.model != "tutr":
        expected, actual = call(cpu)(history), call(gpu)(history)
        np.testing.assert_allclose(actual, expected, rtol=2e-4, atol=2e-4)
        return np.abs(actual - expected).max(), 0.0, 0
    (paths, scores), (gpu_paths, gpu_scores) = (p.candidates(history)[:2] for p in (cpu, gpu))
    np.testing.assert_allclose(gpu_paths, paths, rtol=0, atol=HALF_TOLERANCE[0])
    np.testing.assert_allclose(gpu_scores, scores, rtol=0, atol=HALF_TOLERANCE[1])
    changed = int((scores.argmax(1) != gpu_scores.argmax(1)).sum())
    return np.abs(gpu_paths - paths).max(), np.abs(gpu_scores - scores).max(), changed


def check(profile, backends):
    predictors = {}
    rng = np.random.default_rng(52)
    report = {"social_profile": profile.name, "machine": platform.machine()}
    try:
        for backend in backends:
            predictors[backend] = MODELS[profile.model](PKG / "model" / profile.filename, backend=backend)
        if "tensorrt" in predictors:
            cpu, gpu = predictors["cpu"], predictors["tensorrt"]
            # Exercise dynamic shapes in both directions; never pad fake pedestrians.
            counts = [*range(1, MAX_TRACKS + 1), 4, 1, 12, 2]
            scenes = [people(rng, n) for n in counts * 5]
            # A stationary graph has a zero Laplacian; also exercise realistic offsets.
            scenes.append(np.tile([1.6, -0.2], (3, 8, 1)).astype(np.float32))
            errors = np.array([compare(profile, cpu, gpu, h) for h in scenes])
            report.update(gpu_parity="PASS", track_counts="1..12 + shape changes", engine=gpu.net.path,
                          max_path_error_m=float(errors[:, 0].max()), max_score_error=float(errors[:, 1].max()),
                          changed_modes=f"{int(errors[:, 2].sum())} of {sum(map(len, scenes))} people")
        else:
            report["gpu_parity"] = "NOT RUN (--cpu-only)"
        report["benchmark"] = [{"people": n, **{b: benchmark(call(p), h) for b, p in predictors.items()}}
                               for n in COUNTS for h in [people(rng, n)]]
        print(json.dumps(report, indent=2), flush=True)
    finally:
        for predict in predictors.values():
            predict.close()


if __name__ == "__main__":
    networks = {p.name: p for p in (*PROFILES.values(), FAR, GST_NET) if p.filename}  # the last two run inside near_far and gst only
    weights = list(networks)
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("profiles", nargs="*", metavar="profile", help=f"default: {' '.join(weights)}")
    parser.add_argument("--cpu-only", action="store_true", help="no GPU parity and no GPU timing")
    args = parser.parse_args()
    if unknown := set(args.profiles) - set(weights):
        parser.error(f"unknown profile {', '.join(sorted(unknown))}. Choose from {', '.join(weights)}")
    for name in args.profiles or weights:
        check(networks[name], ("cpu",) if args.cpu_only else ("cpu", "tensorrt"))
