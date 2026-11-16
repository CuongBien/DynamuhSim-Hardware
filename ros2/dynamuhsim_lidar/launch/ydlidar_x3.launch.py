#!/usr/bin/python3
"""ROS 2 Jazzy launch file for YDLIDAR X3 on DynamuhSim."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    share_dir = get_package_share_directory("dynamuhsim_lidar")
    params_file = LaunchConfiguration("params_file").perform(context)
    port = LaunchConfiguration("port").perform(context).strip()
    use_static_tf = LaunchConfiguration("use_static_tf")
    rviz = LaunchConfiguration("rviz")
    rviz_config = os.path.join(share_dir, "rviz", "ydlidar_x3.rviz")

    parameters = [params_file]
    if port:
        parameters.append({"port": port})

    driver_node = Node(
        package="ydlidar_ros2_driver",
        executable="ydlidar_ros2_driver_node",
        name="ydlidar_ros2_driver_node",
        namespace="/",
        output="screen",
        emulate_tty=True,
        parameters=parameters,
    )

    tf2_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_pub_laser",
        condition=IfCondition(use_static_tf),
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.02",
            "--qx", "0.0",
            "--qy", "0.0",
            "--qz", "0.0",
            "--qw", "1.0",
            "--frame-id", "base_link",
            "--child-frame-id", "laser_frame",
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(rviz),
        arguments=["-d", rviz_config],
        output="screen",
    )

    return [driver_node, tf2_node, rviz_node]


def generate_launch_description():
    share_dir = get_package_share_directory("dynamuhsim_lidar")
    default_params = os.path.join(share_dir, "config", "x3.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Path to the YDLIDAR X3 ROS 2 parameters file.",
        ),
        DeclareLaunchArgument(
            "port",
            default_value="",
            description="Optional serial port override (e.g. /dev/ydlidar or /dev/ttyUSB0).",
        ),
        DeclareLaunchArgument(
            "use_static_tf",
            default_value="true",
            description="Publish static transform base_link -> laser_frame.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz2 with Best-Effort /scan preset.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
