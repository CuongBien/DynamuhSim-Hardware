"""Use an existing rectified D435i stream and odometry. No drivers or motor nodes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    grid = PythonExpression(
        [
            "'/social/grid' if '",
            LaunchConfiguration("social_mode"),
            "' == 'mppi' else '/shadow/grid'",
        ]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "social_mode", default_value="shadow", choices=["shadow", "mppi"]
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("social_backend", default_value=EnvironmentVariable("DYNAMUHSIM_SOCIAL_BACKEND", default_value="tensorrt"), choices=["tensorrt", "cpu"]),
            Node(
                package="mecanum_social_grid",
                executable="social_stgcnn",
                output="screen",
                additional_env={"DYNAMUHSIM_SOCIAL_BACKEND": LaunchConfiguration("social_backend")},
                parameters=[
                    {
                        "social_mode": LaunchConfiguration("social_mode"),
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                    }
                ],
                remappings=[("social/grid", grid)],
            ),
            Node(
                package="rviz2", executable="rviz2", name="social_rviz",
                condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=["-d", str(Path(get_package_share_directory("mecanum_social_grid")) / "rviz/social_depth.rviz")],
                parameters=[{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
                output="screen",
            ),
        ]
    )
