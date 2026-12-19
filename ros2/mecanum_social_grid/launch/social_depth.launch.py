"""Use an existing rectified D435i stream and odometry. No drivers or motor nodes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
            Node(
                package="mecanum_social_grid",
                executable="social_stgcnn",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                    }
                ],
                remappings=[("social/grid", grid)],
            ),
        ]
    )
