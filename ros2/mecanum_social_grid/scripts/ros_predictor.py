"""Select one immutable model and time scale for this ROS process."""
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from imm_core import Config, Imm
from rcl_interfaces.msg import ParameterDescriptor
from stgcnn_core import DUAL, PROFILES, ConstantVelocity, DualPredictor, JointPredictor, Predictor
from tutr_core import Tutr

MODELS = {"stgcnn": Predictor, "tutr": Tutr}


def load_predictor(name, imm_config=""):
    """imm_config replaces the installed config/imm.yaml, for example by the output of tune_imm.py."""
    if name not in PROFILES:
        raise ValueError(f"social_profile must be one of {', '.join(PROFILES)}")
    if name == "cv8":
        return ConstantVelocity()
    share = Path(get_package_share_directory("mecanum_social_grid"))
    if name == "imm":
        path = Path(imm_config).expanduser() if imm_config else share / "config/imm.yaml"
        return Imm(Config.load(yaml.safe_load(path.read_text())))
    if name in ("jmid", "jmid_risk"):
        return JointPredictor(share / "model", profile=PROFILES[name])
    if PROFILES[name].joint:
        return DualPredictor(share / "model", profile=PROFILES[name])
    path = share / "model" / PROFILES[name].filename
    return MODELS[PROFILES[name].model](path)


def configured_predictor(node):
    name = node.declare_parameter(
        "social_profile", DUAL.name, ParameterDescriptor(read_only=True)
    ).value
    imm_config = node.declare_parameter("social_imm_config", "", ParameterDescriptor(read_only=True)).value
    predict = load_predictor(name, imm_config)
    if predict.backend == "tensorrt":
        predict.raster(np.zeros(2), [np.zeros((13, 2))], with_mask=False)
    node.get_logger().info(f"Social forecast backend={predict.backend} {predict.profile.status()}")
    return predict
