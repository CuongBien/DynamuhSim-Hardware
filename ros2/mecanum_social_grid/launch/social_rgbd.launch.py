"""E09 YOLO26n RGB-D detections -> TUTR grid. Needs a running D435i (color + aligned depth)
and odom -> base_footprint TF. Starts no camera driver, Nav2 or motor node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    perception = get_package_share_directory("dynamuhsim_perception")
    grid = PythonExpression(
        [
            "'/social/grid' if '",
            LaunchConfiguration("social_mode"),
            "' == 'mppi' else '/shadow/grid'",
        ]
    )
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "social_mode", default_value="shadow", choices=["shadow", "mppi"]
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "start_detector",
                default_value="true",
                choices=["true", "false"],
                description="Start E09 human_detector_node. Set false when "
                "dynamic_perception.launch.py already runs it.",
            ),
            DeclareLaunchArgument(
                "yolo_engine_path",
                default_value=os.path.expanduser("~/.dynamuhsim/models/yolo26n_fp16.engine"),
            ),
            Node(
                package="dynamuhsim_perception",
                executable="human_detector_node",
                name="human_detector_node",
                condition=IfCondition(LaunchConfiguration("start_detector")),
                output="screen",
                parameters=[
                    os.path.join(perception, "config", "dynamic_perception.yaml"),
                    {
                        "odom_frame": "odom",
                        "engine_path": LaunchConfiguration("yolo_engine_path"),
                        "use_sim_time": sim_time,
                    },
                ],
            ),
            Node(
                package="mecanum_social_grid",
                executable="social_tutr",
                output="screen",
                parameters=[{"use_sim_time": sim_time}],
                remappings=[("social/grid", grid)],
            ),
        ]
    )
