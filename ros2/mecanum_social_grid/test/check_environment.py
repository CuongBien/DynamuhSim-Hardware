"""Is this the Jetson, with JetPack's TensorRT, and do the workspace, the venv and the message bindings belong to this checkout?

Read only: loads the engines and frees them again. Run with the Python of the venv after sourcing the workspace.
"""

import ctypes
from importlib.metadata import version
import os
from pathlib import Path
import platform
import sys
import unittest

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
YOLO = Path.home() / ".dynamuhsim/models/yolo26n_fp16.engine"
PACKAGES = ("mecanum_social_grid", "dynamuhsim_perception", "dynamuhsim_perception_msgs", "dynamuhsim_navigation")


class EnvironmentTests(unittest.TestCase):
    def test_jetson(self):
        self.assertEqual(platform.machine(), "aarch64")
        self.assertIn("Jetson", Path("/proc/device-tree/model").read_text())
        self.assertEqual(os.environ.get("ROS_DISTRO"), "jazzy")

    def test_cuda(self):
        cuda, count = ctypes.CDLL("libcuda.so.1"), ctypes.c_int()
        self.assertEqual((cuda.cuInit(0), cuda.cuDeviceGetCount(ctypes.byref(count))), (0, 0))
        self.assertGreaterEqual(count.value, 1)

    def test_tensorrt_is_the_one_of_jetpack(self):
        import tensorrt
        self.assertTrue(tensorrt.__file__.startswith("/usr/lib/"), f"{tensorrt.__file__}: a pip package hides JetPack's")
        print(f"TensorRT {tensorrt.__version__}")

    def test_yolo_engine_loads(self):
        import tensorrt
        if not YOLO.is_file():
            self.skipTest(f"{YOLO} is missing, build it before using the camera")
        engine = tensorrt.Runtime(tensorrt.Logger(tensorrt.Logger.ERROR)).deserialize_cuda_engine(YOLO.read_bytes())
        self.assertIsNotNone(engine, YOLO)
        print("YOLO", [(engine.get_tensor_name(i), tuple(engine.get_tensor_shape(engine.get_tensor_name(i)))) for i in range(engine.num_io_tensors)])

    def test_venv(self):
        venv = Path(os.environ["DYNAMUHSIM_SOCIAL_VENV"]).resolve()
        self.assertEqual(Path(sys.prefix).resolve(), venv)
        for line in (PKG / "model/requirements.txt").read_text().splitlines():
            if "==" in line and not line.startswith("#"):
                name, wanted = line.split(";")[0].split("#")[0].strip().split("==")
                self.assertEqual(version(name), wanted, name)

    def test_workspace_is_built_from_this_checkout(self):
        from ament_index_python.packages import get_package_prefix
        workspace = Path(os.environ["DYNAMUHSIM_WS"]).resolve()
        for name in PACKAGES:
            prefix = Path(get_package_prefix(name)).resolve()
            self.assertEqual(prefix, workspace / "install" / name)
            cache = (workspace / "build" / name / "CMakeCache.txt").read_text().splitlines()
            source = next(line.split("=", 1)[1] for line in cache if line.startswith("CMAKE_HOME_DIRECTORY"))
            self.assertEqual(Path(source).resolve(), PKG.parent / name)

    def test_compiled_files_are_newer_than_their_source(self):
        workspace = Path(os.environ["DYNAMUHSIM_WS"]) / "build"
        for name, output in (("mecanum_social_grid", "libsocial_grid_critic.so"), ("mecanum_social_grid", "libsocial_raster_cuda.so"),
                             ("dynamuhsim_perception", "human_detector_node"), ("dynamuhsim_perception", "sensor_fusion_node")):
            built = (workspace / name / output).stat().st_mtime
            newer = [p.name for folder in ("src", "include") for p in (PKG.parent / name / folder).rglob("*")
                     if p.is_file() and p.stat().st_mtime > built]
            # The raster is compiled from one file, the critic from the others.
            newer = [p for p in newer if name != "mecanum_social_grid" or p.endswith(".cu") == ("cuda" in output)]
            self.assertEqual(newer, [], f"{output} is older, run setup_social.sh")

    def test_message_bindings(self):
        from dynamuhsim_perception_msgs.msg import FusedObject, FusedObjectArray, HumanDetection, HumanDetectionArray
        from mecanum_social_grid.msg import SocialDecision, TimedGrid, TrackForecast
        from rclpy.serialization import deserialize_message, serialize_message
        from rclpy.type_support import check_is_valid_msg_type
        person = TrackForecast(id=7, mean_x=[0.5] * 49, cov_xy=[0.25] * 49)
        for msg in (TimedGrid(forecasts=[person], data=[3] * 9), SocialDecision(), FusedObjectArray(objects=[FusedObject(id=4)]),
                    HumanDetectionArray(detections=[HumanDetection(class_name="person")])):
            check_is_valid_msg_type(type(msg))
            self.assertEqual(deserialize_message(serialize_message(msg), type(msg)), msg)


if __name__ == "__main__":
    unittest.main()
