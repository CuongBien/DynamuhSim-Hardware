#!/usr/bin/python3
"""E08.1 Multisensor Graph SLAM: RTAB-Map + 2D LiDAR + RGB-D + EKF Fused Odometry."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _rtabmap_node_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    params_file = os.path.expanduser(LaunchConfiguration("rtabmap_params_file").perform(context))
    if not params_file:
        params_file = os.path.join(nav_share, "config", "rtabmap_slam.yaml")
    db_path = os.path.expanduser(LaunchConfiguration("database_path").perform(context))
    os.makedirs(os.path.dirname(db_path), exist_ok=True)
    delete_db = LaunchConfiguration("delete_db_on_start").perform(context).lower() == "true"

    cli_args = ["--delete_db_on_start"] if delete_db else []
    rtabmap_node = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        output="screen",
        arguments=cli_args,
        parameters=[
            params_file,
            {
                "database_path": db_path,
                "Mem/IncrementalMemory": "true",
                "Mem/InitWMWithAllNodes": "false",
            },
        ],
        remappings=[
            ("odom", "/odometry/filtered"),
            ("scan", "/scan"),
            ("rgb/image", "/camera/camera/color/image_raw"),
            ("depth/image", "/camera/camera/aligned_depth_to_color/image_raw"),
            ("rgb/camera_info", "/camera/camera/color/camera_info"),
            ("localization_pose", "/amcl_pose"),
        ],
    )
    return [rtabmap_node]


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    bringup_share = get_package_share_directory("dynamuhsim_bringup")

    default_params = os.path.join(nav_share, "config", "rtabmap_slam.yaml")
    default_rviz = os.path.join(nav_share, "rviz", "slam.rviz")
    default_db = os.path.expanduser("~/maps/rtabmap_corridor.db")

    display_env = SetEnvironmentVariable(name="DISPLAY", value=os.environ.get("DISPLAY", ":1"))
    xauth_env = SetEnvironmentVariable(
        name="XAUTHORITY",
        value=os.environ.get("XAUTHORITY", f"/run/user/{os.getuid()}/gdm/Xauthority"),
    )

    robot_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "robot.launch.py")),
                launch_arguments={
                    "use_agent": LaunchConfiguration("use_agent"),
                    "use_lidar": "true",
                    "use_camera": "true",
                    "use_visual_odom": LaunchConfiguration("use_visual_odom"),
                    "use_odom": "true",
                    "use_ekf": "true",
                    "rviz": "false",
                }.items(),
            )
        ],
        scoped=True,
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", default_rviz],
        output="screen",
    )

    return LaunchDescription([
        display_env,
        xauth_env,
        DeclareLaunchArgument("use_agent", default_value="true"),
        DeclareLaunchArgument("use_visual_odom", default_value="false"),
        DeclareLaunchArgument("database_path", default_value=default_db),
        DeclareLaunchArgument("delete_db_on_start", default_value="false"),
        DeclareLaunchArgument("rtabmap_params_file", default_value=default_params),
        DeclareLaunchArgument("rviz", default_value="false"),
        robot_launch,
        OpaqueFunction(function=_rtabmap_node_setup),
        rviz_node,
    ])
