"""Show real ONNX predictions from synthetic XY, without robot drivers or Nav2."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = str(Path(get_package_share_directory("mecanum_social_grid")) / "rviz/social_depth.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("social_profile", default_value="dual", choices=["dual", "near_far", "jmid", "jmid_risk", "full52", "eth", "cv8", "tutr", "imm",
                                       "full52_robust", "tutr_robust"]),
        DeclareLaunchArgument("social_imm_config", default_value=""),
        DeclareLaunchArgument("scenario", default_value="crossing", choices=["crossing", "turning", "standing"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("social_backend", default_value=EnvironmentVariable("DYNAMUHSIM_SOCIAL_BACKEND", default_value="tensorrt"), choices=["tensorrt", "cpu"]),
        Node(package="mecanum_social_grid", executable="social_demo", output="screen",
             additional_env={"DYNAMUHSIM_SOCIAL_BACKEND": LaunchConfiguration("social_backend")},
             parameters=[{"scenario": LaunchConfiguration("scenario"),
                          "social_profile": LaunchConfiguration("social_profile"),
                          "social_imm_config": ParameterValue(LaunchConfiguration("social_imm_config"), value_type=str)}]),
        Node(package="rviz2", executable="rviz2", name="social_demo_rviz", output="screen",
             condition=IfCondition(LaunchConfiguration("rviz")), arguments=["-d", config],
             remappings=[("/social/paths", "/demo/social/paths"), ("/social/slice", "/demo/social/slice")]),
    ])
