"""Backend selection must never silently send requested GPU inference to CPU."""

import ctypes as ct
import os
from pathlib import Path
import sys
import unittest
import tempfile
from unittest.mock import MagicMock, patch

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from stgcnn_core import GST_NET, PROFILES, Predictor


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


    def test_tutr_gpu_failure_is_fatal_without_cpu_fallback(self):
        from tutr_core import Tutr
        module, ort = MagicMock(), MagicMock()
        with patch.dict(os.environ, {}, clear=True), patch.dict(sys.modules, {"tensorrt_backend": module, "onnxruntime": ort}):
            self.assertEqual(Tutr(PKG / "model/tutr.onnx").backend, "tensorrt")
            module.TensorRTEngine.side_effect = RuntimeError("GPU unavailable")
            with self.assertRaisesRegex(RuntimeError, "GPU unavailable"):
                Tutr(PKG / "model/tutr.onnx")
        ort.InferenceSession.assert_not_called()

    def test_tutr_gpu_error_during_a_frame_is_not_hidden(self):
        from tutr_core import Tutr
        module, ort = MagicMock(), MagicMock()
        with patch.dict(sys.modules, {"tensorrt_backend": module, "onnxruntime": ort}):
            predict = Tutr(PKG / "model/tutr.onnx", backend="tensorrt")
            predict.net.side_effect = RuntimeError("CUDA error")
            with self.assertRaisesRegex(RuntimeError, "CUDA error"):
                predict(np.zeros((1, 8, 2)))
        ort.InferenceSession.assert_not_called()

    def test_a_loader_refuses_the_weights_of_another_architecture(self):
        from tutr_core import Tutr
        for cls, name in ((Tutr, "stgcnn.onnx"), (Predictor, "tutr.onnx")):
            with self.assertRaisesRegex(ValueError, "architecture"):
                cls(PKG / "model" / name, backend="cpu")


class FakeGpu:
    """CUDA and TensorRT calls of TensorRTEngine on host memory, with ONNX Runtime doing the arithmetic.

    As on a GPU, work submitted during a graph capture is recorded and does not run until the graph is launched.
    """

    device = "fake"

    def __init__(self, inputs, outputs):
        self.lib, self.inputs, self.outputs = self, inputs, outputs
        self.memory, self.recording, self.graphs, self.contexts = {}, None, {}, 0

    def check(self, code):
        if code:
            raise RuntimeError(f"CUDA error {code}")

    def allocate(self, pointer, size, *_):
        block = ct.create_string_buffer(size)
        self.memory[ct.addressof(block)] = block
        pointer._obj.value = ct.addressof(block)
        return 0

    cudaMalloc = cudaHostAlloc = allocate

    def submit(self, work):
        work() if self.recording is None else self.recording.append(work)
        return 0

    def cudaMemcpyAsync(self, target, source, size, *_):
        return self.submit(lambda to=target.value, start=source.value: ct.memmove(to, start, size))

    def cudaStreamBeginCapture(self, *_):
        self.recording = []
        return 0

    def cudaStreamEndCapture(self, _, graph):
        graph._obj.value = len(self.graphs) + 1
        self.graphs[graph._obj.value], self.recording = self.recording, None
        return 0

    def cudaGraphInstantiateWithFlags(self, executable, graph, _):
        executable._obj.value = graph.value
        return 0

    def cudaGraphLaunch(self, executable, _):
        for work in self.graphs[executable.value]:
            work()
        return 0

    def cudaFree(self, pointer):
        del self.memory[pointer.value]
        return 0

    cudaFreeHost = cudaFree

    def __getattr__(self, name):
        if name.startswith("cuda"):
            return lambda *_: 0  # streams, events and destruction
        raise AttributeError(name)

    # TensorRT: module, Runtime and engine.
    __version__, float32 = "10.16", "float32"

    def Logger(self, _):
        return None

    Logger.WARNING = 0

    def Runtime(self, _):
        return self

    def deserialize_cuda_engine(self, data):
        import onnxruntime as ort
        self.net = ort.InferenceSession(data, providers=["CPUExecutionProvider"])
        self.names = [*self.inputs, *self.outputs]
        self.num_io_tensors = len(self.names)
        return self

    def get_tensor_name(self, i):
        return self.names[i]

    def get_tensor_dtype(self, _):
        return self.float32

    def create_execution_context(self):
        self.contexts += 1
        return FakeContext(self)


class FakeContext:
    def __init__(self, gpu):
        self.gpu, self.address, self.shape = gpu, {}, {}

    def set_tensor_address(self, name, address):
        self.address[name] = address
        return True

    def set_input_shape(self, name, shape):
        self.shape[name] = shape
        return True

    def view(self, name, shape):
        return np.ctypeslib.as_array(ct.cast(self.address[name], ct.POINTER(ct.c_float)), shape=shape)

    def run(self):
        return self.gpu.net.run(self.gpu.outputs, {k: self.view(k, s).copy() for k, s in self.shape.items()})

    def get_tensor_shape(self, name):
        return self.run()[self.gpu.outputs.index(name)].shape

    def execute_async_v3(self, _):
        def work():
            for name, value in zip(self.gpu.outputs, self.run()):
                self.view(name, value.shape)[...] = value
        self.gpu.submit(work)
        return True


KNOWN = {**PROFILES, "gst_net": GST_NET}  # with the network that is no profile of its own


class EngineCallTests(unittest.TestCase):
    """Buffers, shapes and graph replay of TensorRTEngine. Real kernels and FP16 need check_gpu.py on the Jetson."""

    def test_every_model_reads_and_writes_its_own_tensors(self):
        import tensorrt_backend as backend
        from ros_predictor import MODELS
        from tutr_core import HALF_TOLERANCE

        rng = np.random.default_rng(3)
        for name, variable, inputs, outputs, limit in (
                ("full52", "DYNAMUHSIM_SOCIAL_ENGINE", ["v", "a"], ["params"], 1e-5),
                ("eth", "DYNAMUHSIM_SOCIAL_ETH_ENGINE", ["v", "a"], ["params"], 1e-5),
                ("tutr", "DYNAMUHSIM_SOCIAL_TUTR_ENGINE", ["ped", "neighbours", "mask"], ["paths", "logits"], HALF_TOLERANCE[0]),
                ("full52_robust", "DYNAMUHSIM_SOCIAL_ROBUST_ENGINE", ["v", "a"], ["params"], 1e-5),
                ("tutr_robust", "DYNAMUHSIM_SOCIAL_TUTR_ROBUST_ENGINE", ["ped", "neighbours", "mask"], ["paths", "logits"], HALF_TOLERANCE[0]),
                ("gst_net", "DYNAMUHSIM_SOCIAL_GST_ENGINE", ["position", "seen"], ["params"], 1e-5)):
            path = PKG / "model" / KNOWN[name].filename
            load, gpu = MODELS[KNOWN[name].model], FakeGpu(inputs, outputs)
            with tempfile.TemporaryDirectory() as tmp:
                engine = Path(tmp) / "test.engine"
                engine.write_bytes(backend.network(path)[1])
                with patch.object(backend, "CudaRuntime", return_value=gpu), \
                        patch.object(backend, "load_tensorrt", return_value=gpu), patch.dict(os.environ, {variable: str(engine)}):
                    fast = load(path, backend="tensorrt")
            reference = load(path, backend="cpu")
            self.assertEqual((gpu.contexts, len(gpu.graphs)), (12, 12))
            run, expected = ((lambda h, p=p: p.distribution(h, np.arange(8) >= 3 * (np.arange(len(h))[:, None] % 2))[0]) if name == "gst_net" else p
                             for p in (fast, reference))
            for n in (1, 12, 4, 2, 12):
                history = (rng.normal(0, .035, (n, 8, 2)).cumsum(1) + rng.uniform(-2, 2, (n, 1, 2))).astype(np.float32)
                if KNOWN[name].model == "tutr":
                    for a, b, bound in zip(fast.candidates(history), reference.candidates(history), HALF_TOLERANCE):
                        np.testing.assert_allclose(a, b, rtol=0, atol=bound)
                else:
                    np.testing.assert_allclose(run(history), expected(history), rtol=0, atol=limit)
            with self.assertRaisesRegex(ValueError, "1..12"):
                run(np.zeros((13, 8, 2), np.float32))
            fast.close()
            self.assertEqual(gpu.memory, {}, "every buffer is freed")


class EngineCacheTests(unittest.TestCase):
    def test_tutr_builds_a_half_precision_engine_for_one_to_twelve_people(self):
        import tensorrt_backend as backend
        for version, flags in (("10.13", 1 << 3), ("11.5", 0)):
            trt = MagicMock(__version__=version)
            trt.NetworkDefinitionCreationFlag.STRONGLY_TYPED = 3
            builder = trt.Builder.return_value
            builder.create_network.return_value.num_outputs = 0
            builder.build_serialized_network.return_value = b"plan"
            with tempfile.TemporaryDirectory() as tmp, patch.object(backend, "CudaRuntime"), \
                    patch.object(backend, "load_tensorrt", return_value=trt):
                backend.build_engine(PKG / "model/tutr.onnx", Path(tmp) / "tutr.engine")
                self.assertEqual((Path(tmp) / "tutr.engine").read_bytes(), b"plan")
            builder.create_network.assert_called_once_with(flags)
            shapes = {c.args[0]: c.args[1:] for c in builder.create_optimization_profile.return_value.set_shape.call_args_list}
            self.assertEqual(shapes, {"ped": ((1, 8, 2), (4, 8, 2), (12, 8, 2)),
                                      "neighbours": ((1, 8, 8, 2), (4, 8, 8, 2), (12, 8, 8, 2)),
                                      "mask": ((1, 8, 8), (4, 8, 8), (12, 8, 8))})

    def test_tutr_engine_has_its_own_cache_and_override(self):
        from tensorrt_backend import engine_path
        trt, cuda = MagicMock(__version__="10.0"), MagicMock(device="sm87")
        full, tutr = PKG / "model/stgcnn.onnx", PKG / "model/tutr.onnx"
        with patch.dict(os.environ, {"XDG_CACHE_HOME": "/c", "DYNAMUHSIM_SOCIAL_ENGINE": "/tmp/full.engine"}, clear=True):
            path = engine_path(tutr, trt, cuda)
            self.assertEqual(path.parent, Path("/c/dynamuhsim/tutr"))
            self.assertTrue(path.name.endswith("-trt10.0-sm87-fp16-v1.engine"), path.name)
        with patch.dict(os.environ, {"XDG_CACHE_HOME": "/c", "DYNAMUHSIM_SOCIAL_TUTR_ENGINE": "/tmp/tutr.engine"}, clear=True):
            self.assertEqual(engine_path(tutr, trt, cuda), Path("/tmp/tutr.engine"))
            # Engines already built for Full52 stay valid.
            self.assertEqual(engine_path(full, trt, cuda), Path("/c/dynamuhsim/stgcnn/365263639e4182da-trt10.0-sm87-fp32-v1.engine"))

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
