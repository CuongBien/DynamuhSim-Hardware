"""Select one immutable checkpoint and time scale for this ROS process."""
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import ParameterDescriptor
from stgcnn_core import DUAL, PROFILE_NAMES, PROFILES, DualPredictor, Predictor


def load_predictor(name):
    if name not in PROFILE_NAMES:
        raise ValueError("social_profile must be dual, full52 or eth")
    folder = Path(get_package_share_directory("mecanum_social_grid")) / "model"
    return DualPredictor(folder) if name == DUAL.name else Predictor(folder / PROFILES[name].filename)


def configured_predictor(node):
    name = node.declare_parameter(
        "social_profile", DUAL.name, ParameterDescriptor(read_only=True)
    ).value
    predict = load_predictor(name)
    if predict.backend == "tensorrt":
        predict.raster(np.zeros(2), [np.zeros((13, 2))], with_mask=False)
    node.get_logger().info(f"Social-STGCNN backend={predict.backend} {predict.profile.status()}")
    return predict
