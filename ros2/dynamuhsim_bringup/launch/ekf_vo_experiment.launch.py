"""Dual-EKF E07.3 experiment launch: baseline (/odometry/filtered) + VO-fused (/odometry/filtered_vo)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory("dynamuhsim_bringup")
    robot_launch_path = os.path.join(pkg_bringup, "launch", "robot.launch.py")
    vo_launch_path = os.path.join(pkg_bringup, "launch", "visual_odom.launch.py")
    ekf_vo_params = os.path.join(pkg_bringup, "config", "ekf_vo_exp.yaml")

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(robot_launch_path),
        launch_arguments={
            "use_lidar": LaunchConfiguration("use_lidar"),
            "use_camera": "true",
            "use_agent": LaunchConfiguration("use_agent"),
            "use_ekf": "true",
            "use_odom": "true",
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    vo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vo_launch_path),
        launch_arguments={
            "use_camera": "false",
            "use_urdf": "false",
            "use_quality_gate": LaunchConfiguration("use_quality_gate"),
        }.items(),
    )

    ekf_vo_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_vo_node",
        condition=IfCondition(LaunchConfiguration("use_exp_ekf")),
        parameters=[ekf_vo_params],
        remappings=[("odometry/filtered", "/odometry/filtered_vo")],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_lidar", default_value="false"),
        DeclareLaunchArgument("use_agent", default_value="true"),
        DeclareLaunchArgument("use_quality_gate", default_value="true"),
        DeclareLaunchArgument("use_exp_ekf", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        robot_launch,
        vo_launch,
        ekf_vo_node,
    ])
