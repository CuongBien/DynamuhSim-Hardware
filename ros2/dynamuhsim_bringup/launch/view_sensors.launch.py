#!/usr/bin/python3
"""One-command sensor visualization preset (micro-ROS + YDLIDAR X3 + RealSense D435i + RViz2)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory("dynamuhsim_bringup")

    display_env = SetEnvironmentVariable(
        name="DISPLAY", value=os.environ.get("DISPLAY", ":1")
    )
    xauth_env = SetEnvironmentVariable(
        name="XAUTHORITY",
        value=os.environ.get("XAUTHORITY", f"/run/user/{os.getuid()}/gdm/Xauthority"),
    )

    use_agent_arg = DeclareLaunchArgument("use_agent", default_value="true")
    use_lidar_arg = DeclareLaunchArgument("use_lidar", default_value="true")
    use_camera_arg = DeclareLaunchArgument("use_camera", default_value="true")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true")

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "robot.launch.py")),
        launch_arguments={
            "use_agent": LaunchConfiguration("use_agent"),
            "use_lidar": LaunchConfiguration("use_lidar"),
            "use_camera": LaunchConfiguration("use_camera"),
            "use_ekf": "false",
            "use_odom": "false",
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    return LaunchDescription([
        display_env,
        xauth_env,
        use_agent_arg,
        use_lidar_arg,
        use_camera_arg,
        rviz_arg,
        robot_launch,
    ])
