"""Offline conversion only. Pass a checkout of abduallahmohamed/Social-STGCNN."""
import argparse
import hashlib
import importlib.util
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import torch

HERE = Path(__file__).resolve().parent
CHECKPOINT = HERE / "social-stgcnn-eth/val_best.pth"
UPSTREAM = "333d3a57b4d2705e129b21aefefa09c79b2b9ae1"


def verify(path, digest):
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"Expected {path.name} from upstream {UPSTREAM}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    parser.add_argument("--output", type=Path, default=HERE.parent / "model/stgcnn_eth.onnx")
    args = parser.parse_args()
    source = args.checkout / "model.py"
    verify(source, "178e623334a3d91ec5caf5a302de0045e18e959142d07a5bad8a2c05cfbbb968")
    verify(CHECKPOINT, "b7c3065ae15aed21cface1badb819eb8d03122a560e24faf8ed7b9bec71343f2")
    spec = importlib.util.spec_from_file_location("social_stgcnn_upstream", source)
    upstream = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(upstream)
    # Constructor arguments checked against checkpoint/social-stgcnn-eth/args.pkl.
    net = upstream.social_stgcnn(n_stgcnn=1, n_txpcnn=5, input_feat=2, output_feat=5,
                                  seq_len=8, pred_seq_len=12, kernel_size=3)
    net.load_state_dict(torch.load(CHECKPOINT, map_location="cpu", weights_only=True), strict=True)
    net.eval()
    torch.set_num_threads(1)
    with torch.no_grad():
        torch.onnx.export(
            net, (torch.zeros(1, 2, 8, 2), torch.zeros(8, 2, 2)), args.output,
            input_names=["v", "a"], output_names=["params", "adjacency"],
            dynamic_axes={"v": {3: "people"}, "a": {1: "people", 2: "people"},
                          "params": {3: "people"}, "adjacency": {1: "people", 2: "people"}},
            opset_version=17, dynamo=False,
        )
        onnx.checker.check_model(str(args.output))
        session = ort.InferenceSession(str(args.output), providers=["CPUExecutionProvider"])
        rng = np.random.default_rng(42)
        for n in range(1, 13):
            v = rng.normal(0, 0.3, (1, 2, 8, n)).astype("f")
            a = rng.normal(0, 0.2, (8, n, n)).astype("f")
            expected = net(torch.from_numpy(v), torch.from_numpy(a))[0].numpy()
            output = session.run(["params"], {"v": v, "a": a})[0]
            np.testing.assert_allclose(output, expected, atol=2e-5, rtol=2e-5)
    print("PyTorch/ONNX parity N=1..12 OK", hashlib.sha256(args.output.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
