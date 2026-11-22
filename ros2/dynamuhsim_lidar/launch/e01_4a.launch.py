#!/usr/bin/python3
"""One-command E01.4A launch: YDLIDAR X3 (no static TF) + RViz2 in TopDownOrtho on laser_frame."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("dynamuhsim_lidar")
    params_file = os.path.join(share_dir, "config", "x3.yaml")
    rviz_config = os.path.join(share_dir, "rviz", "e01_4a.rviz")

    driver_node = Node(
        package="ydlidar_ros2_driver",
        executable="ydlidar_ros2_driver_node",
        name="ydlidar_ros2_driver_node",
        namespace="/",
        output="screen",
        emulate_tty=True,
        parameters=[params_file],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
    )

    return LaunchDescription([driver_node, rviz_node])
