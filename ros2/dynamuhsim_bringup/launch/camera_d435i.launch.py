#!/usr/bin/python3
"""Launch RealSense D435i (RGB + Depth + PointCloud) with DynamuhSim TF and optional RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("dynamuhsim_bringup")
    desc_share = get_package_share_directory("dynamuhsim_description")

    d435i_params = os.path.join(bringup_share, "config", "d435i.yaml")
    rviz_config = os.path.join(bringup_share, "rviz", "sensors_view.rviz")

    rviz_arg = DeclareLaunchArgument("rviz", default_value="false")
    use_urdf_arg = DeclareLaunchArgument("use_urdf", default_value="true")
    pointcloud_arg = DeclareLaunchArgument("enable_pointcloud", default_value="false")
    align_depth_arg = DeclareLaunchArgument("align_depth", default_value="true")

    urdf_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "display.launch.py")),
                launch_arguments={"use_joint_state_publisher": "true", "rviz": "false"}.items(),
            )
        ],
        condition=IfCondition(LaunchConfiguration("use_urdf")),
        scoped=True,
    )

    camera_node = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="camera",
        name="camera",
        respawn=True, respawn_delay=2.0,  # the robot stands still meanwhile
        # Images larger than the default shared memory of Fast DDS were lost, see the file.
        additional_env={"FASTRTPS_DEFAULT_PROFILES_FILE": os.path.join(bringup_share, "config", "camera_dds.xml")},
        parameters=[
            d435i_params,
            {
                "pointcloud__neon_.enable": LaunchConfiguration("enable_pointcloud"),
                "align_depth.enable": LaunchConfiguration("align_depth"),
            },
        ],
        output="screen",
        emulate_tty=True,
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", rviz_config],
        output="screen",
    )

    return LaunchDescription([rviz_arg, use_urdf_arg, pointcloud_arg, align_depth_arg, urdf_launch, camera_node, rviz_node])
