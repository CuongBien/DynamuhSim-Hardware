"""TensorRT 10 GPU inference; engines are built offline, never in a ROS callback.

Uses the CUDA runtime already supplied by JetPack, without PyTorch/PyCUDA.
Tensor addresses / execute_async_v3 follow NVIDIA's TensorRT 10 Python API.
"""

import ctypes as ct
from ctypes.util import find_library
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import tempfile

import numpy as np


@dataclass(frozen=True)
class Spec:
    """FP32 input and output tensors of one architecture: name to shape for n people."""

    inputs: dict
    outputs: dict
    precision: str = "fp32"  # inside the engine

    @property
    def tensors(self):
        return {**self.inputs, **self.outputs}


SPECS = {
    "stgcnn": Spec({"v": lambda n: (1, 2, 8, n), "a": lambda n: (8, n, n)}, {"params": lambda n: (1, 5, 12, n)}),
    "tutr": Spec({"ped": lambda n: (n, 8, 2), "neighbours": lambda n: (n, 8, 8, 2), "mask": lambda n: (n, 8, 8)},
                 {"paths": lambda n: (n, 50, 12, 2), "logits": lambda n: (n, 50)}, "fp16"),
    "jmid": Spec({"fine": lambda n: (n, 8, 2), "coarse": lambda n: (n, 8, 2), "noise": lambda n: (20, n, 10)},
                 {"paths": lambda n: (20, n, 12, 2)}),
}
ENGINE_OVERRIDES = {"full52": "DYNAMUHSIM_SOCIAL_ENGINE", "eth": "DYNAMUHSIM_SOCIAL_ETH_ENGINE", "far": "DYNAMUHSIM_SOCIAL_FAR_ENGINE", "joint": "DYNAMUHSIM_SOCIAL_JMID_ENGINE",
                    "tutr": "DYNAMUHSIM_SOCIAL_TUTR_ENGINE", "full52_robust": "DYNAMUHSIM_SOCIAL_ROBUST_ENGINE",
                    "tutr_robust": "DYNAMUHSIM_SOCIAL_TUTR_ROBUST_ENGINE"}


class CudaRuntime:
    def __init__(self):
        candidates = [find_library("cudart"), "/usr/local/cuda/lib64/libcudart.so"]
        for name in filter(None, candidates):
            try:
                self.lib = ct.CDLL(name)
                break
            except OSError:
                pass
        else:
            raise RuntimeError("CUDA runtime missing. Install the JetPack CUDA runtime on the Jetson.")
        signatures = {
            "cudaGetErrorString": ([ct.c_int], ct.c_char_p),
            "cudaGetDevice": ([ct.POINTER(ct.c_int)], ct.c_int),
            "cudaDeviceGetAttribute": ([ct.POINTER(ct.c_int), ct.c_int, ct.c_int], ct.c_int),
            "cudaMalloc": ([ct.POINTER(ct.c_void_p), ct.c_size_t], ct.c_int),
            "cudaFree": ([ct.c_void_p], ct.c_int),
            "cudaHostAlloc": ([ct.POINTER(ct.c_void_p), ct.c_size_t, ct.c_uint], ct.c_int),
            "cudaHostGetDevicePointer": ([ct.POINTER(ct.c_void_p), ct.c_void_p, ct.c_uint], ct.c_int),
            "cudaFreeHost": ([ct.c_void_p], ct.c_int),
            "cudaStreamCreateWithFlags": ([ct.POINTER(ct.c_void_p), ct.c_uint], ct.c_int),
            "cudaStreamDestroy": ([ct.c_void_p], ct.c_int),
            "cudaStreamSynchronize": ([ct.c_void_p], ct.c_int),
            "cudaEventCreateWithFlags": ([ct.POINTER(ct.c_void_p), ct.c_uint], ct.c_int),
            "cudaEventDestroy": ([ct.c_void_p], ct.c_int),
            "cudaEventRecord": ([ct.c_void_p, ct.c_void_p], ct.c_int),
            "cudaEventSynchronize": ([ct.c_void_p], ct.c_int),
            "cudaMemcpyAsync": ([ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_int, ct.c_void_p], ct.c_int),
            "cudaStreamBeginCapture": ([ct.c_void_p, ct.c_int], ct.c_int),
            "cudaStreamEndCapture": ([ct.c_void_p, ct.POINTER(ct.c_void_p)], ct.c_int),
            "cudaGraphInstantiateWithFlags": ([ct.POINTER(ct.c_void_p), ct.c_void_p, ct.c_ulonglong], ct.c_int),
            "cudaGraphLaunch": ([ct.c_void_p, ct.c_void_p], ct.c_int),
            "cudaGraphDestroy": ([ct.c_void_p], ct.c_int),
            "cudaGraphExecDestroy": ([ct.c_void_p], ct.c_int),
        }
        for name, (args, result) in signatures.items():
            function = getattr(self.lib, name)
            function.argtypes, function.restype = args, result
        device = ct.c_int()
        self.check(self.lib.cudaGetDevice(ct.byref(device)))
        major, minor = ct.c_int(), ct.c_int()
        # cudaDevAttrComputeCapabilityMajor / Minor, driver_types.h.
        self.check(self.lib.cudaDeviceGetAttribute(ct.byref(major), 75, device.value))
        self.check(self.lib.cudaDeviceGetAttribute(ct.byref(minor), 76, device.value))
        self.device = f"sm{major.value}{minor.value}"

    def check(self, code):
        if code:
            reason = self.lib.cudaGetErrorString(code).decode("utf-8", errors="replace")
            raise RuntimeError(f"CUDA error {code}: {reason}. GPU inference is required; no CPU fallback.")


def load_tensorrt():
    try:
        import tensorrt as trt
    except ImportError as exc:
        raise RuntimeError("TensorRT Python bindings missing. Run bash setup_social.sh on the Jetson (JetPack TensorRT 10).") from exc
    if int(trt.__version__.split(".")[0]) < 10:
        raise RuntimeError("Social forecasting requires TensorRT 10 or newer.")
    return trt


def network(model):
    """Profile and ONNX graph the engine of this model file is built from."""
    from stgcnn_core import checked_profile

    data = model.read_bytes()
    profile = checked_profile(model, data)
    if profile.model == "tutr":
        from tutr_onnx import batched
        data = batched(data, half=True)
    return profile, data


def engine_path(model, trt, cuda):
    profile, data = network(model)
    # One override per model: an existing Full52 engine must never be loaded for other weights.
    override = os.environ.get(ENGINE_OVERRIDES[profile.name])
    if override:
        return Path(override).expanduser()
    digest = hashlib.sha256(data).hexdigest()[:16]
    cache = Path(os.environ.get("XDG_CACHE_HOME", str(Path.home() / ".cache")))
    precision = SPECS[profile.model].precision
    return cache / "dynamuhsim" / profile.model / f"{digest}-trt{trt.__version__}-{cuda.device}-{precision}-v1.engine"


def build_engine(model, target=None, *, force=False):
    """Build a GPU-only engine covering every supported pedestrian count."""
    from stgcnn_core import MAX_TRACKS

    model = Path(model)
    social, data = network(model)
    spec = SPECS[social.model]
    cuda, trt = CudaRuntime(), load_tensorrt()
    target = Path(target) if target else engine_path(model, trt, cuda)
    logger = trt.Logger(trt.Logger.WARNING)
    if target.is_file() and not force:
        # Reuse a validated cache. Re-running setup must not start tactic search
        # or rewrite a working engine on a memory-constrained Jetson.
        with trt.Runtime(logger) as runtime:
            engine = runtime.deserialize_cuda_engine(target.read_bytes())
            if engine is None or {engine.get_tensor_name(i) for i in range(engine.num_io_tensors)} != set(spec.tensors):
                raise RuntimeError(f"Invalid cached engine {target}. Rebuild with tensorrt_backend.py --model {model} --force.")
            del engine
        print(f"Reusing validated TensorRT engine -> {target}", flush=True)
        return target
    builder = trt.Builder(logger)
    builder.max_threads = 1
    flags = 0
    if spec.precision == "fp16" and int(trt.__version__.split(".")[0]) < 11:
        # Take precision from the ONNX types. TensorRT 11 always does and has no FP16 builder flag.
        flags = 1 << int(trt.NetworkDefinitionCreationFlag.STRONGLY_TYPED)
    graph = builder.create_network(flags)
    parser = trt.OnnxParser(graph, logger)
    if not parser.parse(data):
        raise RuntimeError("TensorRT ONNX parse failed: " + "; ".join(str(parser.get_error(i)) for i in range(parser.num_errors)))
    # Social-STGCNN's adjacency output is diagnostic-only; the predictor needs params alone.
    for index in reversed(range(graph.num_outputs)):
        tensor = graph.get_output(index)
        if tensor.name not in spec.outputs:
            graph.unmark_output(tensor)
    profile = builder.create_optimization_profile()
    for name, shape in spec.inputs.items():
        profile.set_shape(name, shape(1), shape(4), shape(MAX_TRACKS))
    config = builder.create_builder_config()
    config.add_optimization_profile(profile)
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 256 * 1024 * 1024)
    # Keep forecast accuracy comparable to the reference CPU model.
    config.clear_flag(trt.BuilderFlag.TF32)
    config.max_aux_streams = 0
    print(f"Building {social.name} TensorRT GPU engine ({cuda.device}, {spec.precision.upper()}, N=1..{MAX_TRACKS}) -> {target}", flush=True)
    serialized = builder.build_serialized_network(graph, config)
    if serialized is None:
        raise RuntimeError("TensorRT engine build failed; see TensorRT errors above.")
    target.parent.mkdir(parents=True, exist_ok=True)
    # An interrupted build must never leave a partial engine for the ROS node.
    with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as handle:
        temporary = Path(handle.name)
        try:
            handle.write(bytes(serialized))
            handle.flush()
            os.fsync(handle.fileno())
            os.replace(temporary, target)
            directory = os.open(target.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            temporary.unlink(missing_ok=True)
    return target


class TensorRTEngine:
    def __init__(self, model):
        from stgcnn_core import MAX_TRACKS

        model = Path(model)
        self.spec = SPECS[network(model)[0].model]
        self.raster_kernel = None
        self.buffers = {}
        self.contexts, self.graphs = {}, {}
        self.host_pointers, self.inputs = [], {}
        self.stream, self.done = ct.c_void_p(), ct.c_void_p()
        self.engine = self.runtime = None
        self.cuda = CudaRuntime()
        trt = load_tensorrt()
        path = engine_path(model, trt, self.cuda)
        if not path.is_file():
            raise RuntimeError(f"Missing TensorRT engine: {path}. Run bash setup_social.sh to build it before launching.")
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(path.read_bytes())
        if self.engine is None:
            raise RuntimeError(f"Cannot load TensorRT engine {path}. Rebuild with bash setup_social.sh on this Jetson.")
        names = {self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)}
        if names != set(self.spec.tensors):
            raise RuntimeError("Unexpected TensorRT engine I/O; rebuild with bash setup_social.sh.")
        try:
            self.cuda.check(self.cuda.lib.cudaStreamCreateWithFlags(ct.byref(self.stream), 1))
            # Blocking event synchronization lets the CPU sleep while GPU work runs.
            self.cuda.check(self.cuda.lib.cudaEventCreateWithFlags(ct.byref(self.done), 3))
            for name, shape in self.spec.tensors.items():
                if self.engine.get_tensor_dtype(name) != trt.float32:
                    raise RuntimeError(f"Expected FP32 tensor: {name}")
                pointer = ct.c_void_p()
                self.cuda.check(self.cuda.lib.cudaMalloc(ct.byref(pointer), int(np.prod(shape(MAX_TRACKS))) * 4))
                self.buffers[name] = pointer
            self.outputs = {}
            for n in range(1, MAX_TRACKS + 1):
                self.inputs[n] = {name: self.pinned(shape(n)) for name, shape in self.spec.inputs.items()}
                self.outputs[n] = {name: self.pinned(shape(n)) for name, shape in self.spec.outputs.items()}
            # One fixed-shape context/graph per true N avoids padding fake people.
            # Replaying a graph replaces dozens of CPU kernel-launch submissions.
            for n in self.outputs:
                self.capture(n)
            self.path = str(path)
        except Exception:
            self.close()
            raise

    def pinned(self, shape, element=ct.c_float, *, mapped=False):
        size = int(np.prod(shape))
        pointer = ct.c_void_p()
        flags = 2 if mapped else 0  # cudaHostAllocMapped on Jetson shared DRAM
        self.cuda.check(self.cuda.lib.cudaHostAlloc(ct.byref(pointer), size * ct.sizeof(element), flags))
        self.host_pointers.append(pointer)
        view = np.ctypeslib.as_array(ct.cast(pointer, ct.POINTER(element)), shape=(size,)).reshape(shape)
        view.fill(0)
        if not mapped:
            return view
        device = ct.c_void_p()
        self.cuda.check(self.cuda.lib.cudaHostGetDevicePointer(ct.byref(device), pointer, 0))
        return view, device

    def prepare_raster(self):
        from ament_index_python.packages import get_package_prefix
        from stgcnn_core import MAX_TRACKS, SIZE

        path = Path(get_package_prefix("mecanum_social_grid")) / "lib/libsocial_raster_cuda.so"
        if not path.is_file():
            raise RuntimeError(f"Missing CUDA raster library {path}. Rebuild with bash setup_social.sh.")
        kernel = ct.CDLL(str(path)).social_raster
        kernel.argtypes = [ct.c_void_p, ct.c_int, ct.c_int, ct.c_int, ct.c_float, ct.c_float,
                           ct.c_float, ct.c_void_p, ct.c_void_p, ct.c_void_p]
        kernel.restype = ct.c_int
        spread = ct.CDLL(str(path)).social_raster_spread
        spread.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_int, ct.c_int, ct.c_int, ct.c_float,
                           ct.c_float, ct.c_void_p, ct.c_void_p, ct.c_void_p]
        spread.restype = ct.c_int
        self.spread_kernel = spread
        self.xy, self.d_xy = self.pinned((13 * MAX_TRACKS, 2), ct.c_double, mapped=True)
        self.shape, self.d_shape = self.pinned((13 * MAX_TRACKS, 4), ct.c_float, mapped=True)
        self.cost, self.d_cost = self.pinned((13, SIZE, SIZE), ct.c_ubyte, mapped=True)
        self.mask, self.d_mask = self.pinned((13, SIZE, SIZE), ct.c_ubyte, mapped=True)
        self.raster_kernel = kernel

    def raster(self, center, paths, covs=None, *, with_mask):
        from stgcnn_core import MAX_TRACKS, RADIUS, RESOLUTION, SIGMA, SIZE, spread_shapes

        n = len(paths)
        values = np.asarray(paths, dtype=np.float64)
        if not 1 <= n <= MAX_TRACKS or values.shape != (n, 13, 2) or not np.isfinite(values).all():
            raise ValueError("Expected 1..12 finite paths with 13 XY points")
        if self.raster_kernel is None:
            self.prepare_raster()
        origin = (np.floor(center / RESOLUTION) - SIZE // 2) * RESOLUTION
        self.xy[:13 * n] = ((values - origin) / RESOLUTION).transpose(1, 0, 2).reshape(-1, 2)
        mask = self.d_mask if with_mask else None
        if covs is None:
            self.cuda.check(self.raster_kernel(
                self.d_xy, n, 13, SIZE, RESOLUTION, RADIUS**2, 2 * SIGMA**2, self.d_cost, mask, self.stream))
        else:
            shapes = spread_shapes(covs)
            if shapes.shape != (n, 13, 4):
                raise ValueError("Expected one covariance per path point")
            self.shape[:13 * n] = shapes.transpose(1, 0, 2).reshape(-1, 4)
            self.cuda.check(self.spread_kernel(
                self.d_xy, self.d_shape, n, 13, SIZE, RESOLUTION, RADIUS**2, self.d_cost, mask, self.stream))
        self.wait()
        # The returned arrays can outlive this frame and its mapped scratch space.
        return origin, self.cost.copy(), self.mask.copy() if with_mask else None

    def copy_inputs(self, n):
        for name, value in self.inputs[n].items():
            self.cuda.check(self.cuda.lib.cudaMemcpyAsync(self.buffers[name], ct.c_void_p(value.ctypes.data), value.nbytes, 1, self.stream))

    def capture(self, n):
        context = self.engine.create_execution_context()
        if context is None:
            raise RuntimeError("Failed to create TensorRT execution context.")
        self.contexts[n] = context
        for name, pointer in self.buffers.items():
            if not context.set_tensor_address(name, pointer.value):
                raise RuntimeError(f"Cannot bind TensorRT tensor {name}")
        for name, value in self.inputs[n].items():
            if not context.set_input_shape(name, value.shape):
                raise RuntimeError(f"TensorRT rejected input shape for {name}: {value.shape}")
        for name, value in self.outputs[n].items():
            if tuple(context.get_tensor_shape(name)) != value.shape:
                raise RuntimeError(f"Unexpected TensorRT {name} shape.")
        # First enqueue after a shape change prepares internal TRT resources.
        self.copy_inputs(n)
        if not context.execute_async_v3(self.stream.value):
            raise RuntimeError("TensorRT GPU warm-up failed.")
        self.wait()
        graph, executable = ct.c_void_p(), ct.c_void_p()
        self.cuda.check(self.cuda.lib.cudaStreamBeginCapture(self.stream, 0))
        enqueued = False
        capture_error = None
        try:
            self.copy_inputs(n)
            enqueued = context.execute_async_v3(self.stream.value)
            for name, out in self.outputs[n].items():
                self.cuda.check(self.cuda.lib.cudaMemcpyAsync(ct.c_void_p(out.ctypes.data), self.buffers[name], out.nbytes, 2, self.stream))
        except Exception as exc:
            capture_error = exc
        finally:
            capture_result = self.cuda.lib.cudaStreamEndCapture(self.stream, ct.byref(graph))
        try:
            if capture_error is not None:
                raise capture_error
            self.cuda.check(capture_result)
            if not enqueued:
                raise RuntimeError("TensorRT CUDA Graph capture failed.")
            self.cuda.check(self.cuda.lib.cudaGraphInstantiateWithFlags(ct.byref(executable), graph, 0))
            self.graphs[n] = executable
        finally:
            if graph:
                self.cuda.lib.cudaGraphDestroy(graph)

    def wait(self):
        self.cuda.check(self.cuda.lib.cudaEventRecord(self.done, self.stream))
        self.cuda.check(self.cuda.lib.cudaEventSynchronize(self.done))

    def __call__(self, *values):
        """Inputs in the order of the spec. The outputs are reused by the next call."""
        shapes = [value.shape for value in values]
        n = next((n for n, views in self.inputs.items() if [v.shape for v in views.values()] == shapes), None)
        if n is None:
            raise ValueError("TensorRT expects 1..12 tracks with 8 observations.")
        for view, value in zip(self.inputs[n].values(), values):
            np.copyto(view, value)
        self.cuda.check(self.cuda.lib.cudaGraphLaunch(self.graphs[n], self.stream))
        self.wait()
        out = tuple(self.outputs[n].values())
        return out if len(out) > 1 else out[0]

    def close(self):
        # Context must release its references before freeing bound device buffers.
        if self.stream:
            self.cuda.lib.cudaStreamSynchronize(self.stream)
        for graph in self.graphs.values():
            self.cuda.lib.cudaGraphExecDestroy(graph)
        self.graphs.clear()
        self.contexts.clear()
        self.inputs.clear()
        self.outputs = {}
        self.raster_kernel = self.spread_kernel = self.xy = self.shape = self.cost = self.mask = None
        for pointer in self.host_pointers:
            self.cuda.lib.cudaFreeHost(pointer)
        self.host_pointers.clear()
        for pointer in self.buffers.values():
            self.cuda.lib.cudaFree(pointer)
        self.buffers.clear()
        if self.done:
            self.cuda.lib.cudaEventDestroy(self.done)
            self.done = ct.c_void_p()
        if self.stream:
            self.cuda.lib.cudaStreamDestroy(self.stream)
            self.stream = ct.c_void_p()
        self.engine = self.runtime = None


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Build a social forecast TensorRT GPU engine, without ROS/drivers.")
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--force", action="store_true", help="Rebuild even if the cached engine is valid")
    args = parser.parse_args()
    print(build_engine(args.model, args.output, force=args.force))
