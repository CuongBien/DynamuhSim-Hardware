"""Real GPU parity + CPU-time benchmark, with no ROS graph or robot hardware."""

import json
from pathlib import Path
import sys
from time import perf_counter, process_time

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from stgcnn_core import MAX_TRACKS, PROFILES, Predictor


def benchmark(predict, history, repeats=100):
    for _ in range(10):
        predict(history)
    latency = []
    cpu = process_time()
    start = perf_counter()
    for _ in range(repeats):
        tick = perf_counter()
        predict(history)
        latency.append((perf_counter() - tick) * 1000)
    wall_ms = (perf_counter() - start) * 1000
    cpu_ms = (process_time() - cpu) * 1000
    return {"wall_mean_ms": wall_ms / repeats, "cpu_mean_ms": cpu_ms / repeats,
            "latency_p95_ms": float(np.percentile(latency, 95))}


def check(profile):
    model = PKG / "model" / profile.filename
    cpu = Predictor(model, backend="cpu")
    gpu = Predictor(model, backend="tensorrt")
    rng = np.random.default_rng(52)
    results = []
    try:
        # Exercise dynamic shapes in both directions; never pad fake pedestrians.
        for n in [*range(1, MAX_TRACKS + 1), 4, 1, 12, 2]:
            history = rng.normal(0, 0.035, (n, 8, 2)).astype(np.float32).cumsum(1)
            history += rng.uniform(-2, 2, (n, 1, 2)).astype(np.float32)
            expected, actual = cpu(history), gpu(history)
            np.testing.assert_allclose(actual, expected, rtol=2e-4, atol=2e-4)
        # A stationary graph has a zero Laplacian; also exercise realistic offsets.
        still = np.tile([1.6, -0.2], (3, 8, 1)).astype(np.float32)
        np.testing.assert_allclose(gpu(still), cpu(still), rtol=2e-4, atol=2e-4)
        for n in (1, 4, 12):
            history = rng.normal(0, 0.04, (n, 8, 2)).astype(np.float32).cumsum(1)
            results.append({"tracks": n, "cpu": benchmark(cpu, history), "tensorrt": benchmark(gpu, history)})
        print(json.dumps({"social_profile": profile.name, "gpu_parity": "PASS", "track_counts": "1..12 + shape changes",
                          "engine": gpu.net.path, "benchmark": results}, indent=2), flush=True)
    finally:
        gpu.close()
        cpu.close()


if __name__ == "__main__":
    for profile in PROFILES.values():
        check(profile)
