"""Backend selection must never silently send requested GPU inference to CPU."""

import os
from pathlib import Path
import sys
import unittest
import tempfile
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


class EngineCacheTests(unittest.TestCase):
    def test_profiles_use_different_weights_and_engine_overrides(self):
        from tensorrt_backend import engine_path
        full = PKG / "model/stgcnn.onnx"
        eth = PKG / "model/stgcnn_eth.onnx"
        trt, cuda = MagicMock(), MagicMock()
        trt.__version__ = "10.0"
        with patch.dict(os.environ, {"DYNAMUHSIM_SOCIAL_ENGINE": "/tmp/full.engine"}, clear=True):
            self.assertEqual(engine_path(full, trt, cuda), Path("/tmp/full.engine"))
            self.assertNotEqual(engine_path(full, trt, cuda), engine_path(eth, trt, cuda))
        with tempfile.TemporaryDirectory() as tmp:
            swapped = Path(tmp) / eth.name
            swapped.write_bytes(full.read_bytes())
            with self.assertRaisesRegex(ValueError, "checksum"):
                Predictor(swapped, backend="cpu")

    def cached(self, tmp, *, valid=True, force=False):
        import tensorrt_backend as backend
        target = Path(tmp) / "stgcnn.engine"
        target.write_bytes(b"cached plan")
        trt = MagicMock()
        engine = trt.Runtime.return_value.__enter__.return_value.deserialize_cuda_engine.return_value
        if valid:
            engine.num_io_tensors = 3
            engine.get_tensor_name.side_effect = ["v", "a", "params"]
        else:
            trt.Runtime.return_value.__enter__.return_value.deserialize_cuda_engine.return_value = None
        builder = trt.Builder.return_value
        builder.create_network.return_value.num_outputs = 0
        builder.build_serialized_network.return_value = b"rebuilt plan"
        with patch.object(backend, "CudaRuntime"), patch.object(backend, "load_tensorrt", return_value=trt):
            result = backend.build_engine(PKG / "model/stgcnn.onnx", target, force=force)
        return result, trt

    def test_valid_cache_does_not_build_or_replace_engine(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, trt = self.cached(tmp)
            self.assertEqual(path.read_bytes(), b"cached plan")
            trt.Builder.assert_not_called()

    def test_invalid_cache_reports_error_without_tactic_search(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(RuntimeError, "Invalid cached engine"):
                self.cached(tmp, valid=False)

    def test_force_explicitly_rebuilds_existing_cache(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, trt = self.cached(tmp, force=True)
            self.assertEqual(path.read_bytes(), b"rebuilt plan")
            trt.Builder.assert_called_once()


if __name__ == "__main__":
    unittest.main()
