"""LiDAR tracker + forecast only. Does not start drivers, Nav2 or a command owner."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    mode = LaunchConfiguration("social_mode").perform(context)
    topic = "/social/grid" if mode == "mppi" else "/shadow/grid"
    clock = {
        "use_sim_time": ParameterValue(
            LaunchConfiguration("use_sim_time"), value_type=bool
        )
    }
    config = (
        Path(get_package_share_directory("dynamuhsim_perception"))
        / "config"
        / "dynamic_perception.yaml"
    )
    return [
        Node(
            package="dynamuhsim_perception",
            executable="dynamic_perception_node",
            name="dynamic_perception_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_social_tracker")),
            parameters=[str(config), clock],
        ),
        Node(
            package="mecanum_social_grid",
            executable="social_stgcnn",
            output="screen",
            parameters=[clock],
            remappings=[("social/grid", topic)],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "social_mode", default_value="shadow", choices=["shadow", "mppi"]
            ),
            DeclareLaunchArgument(
                "start_social_tracker", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value="false", choices=["true", "false"]
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
