"""Backend selection must never silently send requested GPU inference to CPU."""

import os
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from stgcnn_core import Predictor


class BackendTests(unittest.TestCase):
    def test_default_is_gpu(self):
        module = MagicMock()
        with patch.dict(os.environ, {}, clear=True), patch.dict(sys.modules, {"tensorrt_backend": module}):
            predict = Predictor(PKG / "model/stgcnn.onnx")
        self.assertEqual(predict.backend, "tensorrt")
        module.TensorRTEngine.assert_called_once()
        predict.close()
        module.TensorRTEngine().close.assert_called_once()

    def test_gpu_failure_is_fatal_without_cpu_fallback(self):
        module = MagicMock()
        module.TensorRTEngine.side_effect = RuntimeError("GPU unavailable")
        ort = MagicMock()
        with patch.dict(sys.modules, {"tensorrt_backend": module, "onnxruntime": ort}):
            with self.assertRaisesRegex(RuntimeError, "GPU unavailable"):
                Predictor(PKG / "model/stgcnn.onnx", backend="tensorrt")
        ort.InferenceSession.assert_not_called()

    def test_explicit_cpu_reference_is_single_threaded_without_spinning(self):
        ort = MagicMock()
        with patch.dict(sys.modules, {"onnxruntime": ort}):
            predict = Predictor(PKG / "model/stgcnn.onnx", backend="cpu")
        self.assertEqual(predict.backend, "cpu")
        options = ort.SessionOptions()
        self.assertEqual(options.intra_op_num_threads, 1)
        self.assertEqual(options.inter_op_num_threads, 1)
        options.add_session_config_entry.assert_any_call("session.intra_op.allow_spinning", "0")

    def test_invalid_backend_rejected(self):
        with self.assertRaisesRegex(ValueError, "backend"):
            Predictor(PKG / "model/stgcnn.onnx", backend="automatic")

    def test_gpu_output_shape_and_nonfinite_values_rejected(self):
        module = MagicMock()
        with patch.dict(sys.modules, {"tensorrt_backend": module}):
            predict = Predictor(PKG / "model/stgcnn.onnx", backend="tensorrt")
        for out in (np.zeros((1, 5, 12, 2)), np.full((1, 5, 12, 1), np.nan)):
            predict.net.return_value = out
            with self.assertRaisesRegex(ValueError, "output"):
                predict(np.zeros((1, 8, 2)))


if __name__ == "__main__":
    unittest.main()
