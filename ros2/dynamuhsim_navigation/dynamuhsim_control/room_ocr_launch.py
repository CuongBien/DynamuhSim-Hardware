"""Launch helper for the E11 room OCR node (used by room_ocr / navigation launches)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_VENV_PYTHON = "~/.dynamuhsim/venvs/room_ocr/bin/python3"


def room_ocr_actions(context, overrides=None):
    """Shared by navigation.launch.py (use_room_ocr:=true)."""
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    params_file = LaunchConfiguration(
        "room_ocr_params", default=os.path.join(nav_share, "config", "room_ocr.yaml")).perform(context)
    python = LaunchConfiguration("ocr_python", default=DEFAULT_VENV_PYTHON).perform(context).strip()
    python = os.path.expanduser(python)
    actions = []
    if python and not os.path.exists(python):
        actions.append(LogInfo(msg=f"Room OCR: {python} not found, using the system python3"))
        python = ""
    params = {}
    for key in ("model_dir", "allowed_rooms", "room_pattern"):
        value = LaunchConfiguration(key, default="").perform(context)
        if value:
            params[key] = value
    params.update(overrides or {})
    actions.append(Node(
        package="dynamuhsim_navigation",
        executable="room_ocr_node.py",
        name="room_ocr_node",
        prefix=[python] if python else None,
        parameters=[params_file, params, {
            "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time", default="false"),
                                           value_type=bool)}],
        output="screen",
    ))
    return actions
