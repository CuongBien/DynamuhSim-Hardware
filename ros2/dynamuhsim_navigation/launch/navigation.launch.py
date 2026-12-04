#!/usr/bin/python3
"""Launch Nav2 corridor/room navigation for DynamuhSim (LiDAR ICP odom by default, or wheel+EKF)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    bringup_share = get_package_share_directory("dynamuhsim_bringup")
    nav2_share = get_package_share_directory("nav2_bringup")

    default_map = os.path.join(nav_share, "maps", "room.yaml")
    default_params = os.path.join(nav_share, "config", "nav2_mecanum.yaml")
    icp_params = os.path.join(nav_share, "config", "icp_odom.yaml")
    rviz_config = os.path.join(nav_share, "rviz", "nav2.rviz")

    display_env = SetEnvironmentVariable(
        name="DISPLAY", value=os.environ.get("DISPLAY", ":1")
    )
    xauth_env = SetEnvironmentVariable(
        name="XAUTHORITY",
        value=os.environ.get("XAUTHORITY", f"/run/user/{os.getuid()}/gdm/Xauthority"),
    )

    map_arg = DeclareLaunchArgument("map", default_value=default_map)
    params_arg = DeclareLaunchArgument("nav2_params_file", default_value=default_params)
    odom_source_arg = DeclareLaunchArgument(
        "odom_source",
        default_value="lidar",
        description="Odometry source: 'lidar' (icp_odometry) or 'wheel_ekf' (encoders + IMU EKF).",
    )
    use_agent_arg = DeclareLaunchArgument("use_agent", default_value="true")
    use_camera_arg = DeclareLaunchArgument("use_camera", default_value="false")
    use_visual_odom_arg = DeclareLaunchArgument(
        "use_visual_odom",
        default_value="false",
        description="Fuse /visual/odom_validated (vx, vy) into EKF when odom_source:=wheel_ekf.",
    )
    allow_strafe_arg = DeclareLaunchArgument(
        "allow_strafe",
        default_value="true",
        description="Enabled after E03.1 verified 2L+2R X-pattern strafe; set false to lock out lateral vy.",
    )
    owner_arg = DeclareLaunchArgument("external_command_owner", default_value="false", description="True when native Website bridge owns the sole motor output")
    motor_arg = DeclareLaunchArgument("enable_motor_output", default_value="false", description="Operator-only activation; no implicit autonomous lease")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true")

    use_wheel_ekf = PythonExpression(["'", LaunchConfiguration("odom_source"), "' == 'wheel_ekf'"])
    use_lidar_odom = PythonExpression(["'", LaunchConfiguration("odom_source"), "' == 'lidar'"])
    enable_visual_odom = PythonExpression([
        "'true' if ('", LaunchConfiguration("odom_source"), "' == 'wheel_ekf' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() == 'true') else 'false'"
    ])

    robot_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "robot.launch.py")),
                launch_arguments={
                    "use_agent": LaunchConfiguration("use_agent"),
                    "use_lidar": "true",
                    "use_camera": LaunchConfiguration("use_camera"),
                    "use_visual_odom": enable_visual_odom,
                    "use_odom": use_wheel_ekf,
                    "use_ekf": use_wheel_ekf,
                    "rviz": "false",
                }.items(),
            )
        ],
        scoped=True,
    )

    icp_odom_node = Node(
        package="rtabmap_odom",
        executable="icp_odometry",
        name="icp_odometry",
        condition=IfCondition(use_lidar_odom),
        parameters=[icp_params],
        remappings=[
            ("scan", "/scan"),
            ("scan_cloud", "/unused_scan_cloud"),
            ("odom", "/odom"),
        ],
        output="screen",
    )

    cmd_vel_bridge = Node(
        package="dynamuhsim_navigation",
        executable="cmd_vel_bridge_node.py",
        condition=UnlessCondition(LaunchConfiguration("external_command_owner")),
        parameters=[{
            "in_topic": "/cmd_vel",
            "out_topic": "/dynamuhsim/cmd_vel",
            "allow_strafe": LaunchConfiguration("allow_strafe"),
            "enable_output": LaunchConfiguration("enable_motor_output"),
            "max_vx": 0.10,
            "max_vy": 0.10,
            "max_wz": 0.30,
        }],
        output="screen",
    )

    nav2_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_share, "launch", "bringup_launch.py")),
                launch_arguments={
                    "slam": "False",
                    "map": LaunchConfiguration("map"),
                    "use_sim_time": "false",
                    "params_file": LaunchConfiguration("nav2_params_file"),
                    "autostart": "true",
                    "use_composition": "False",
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
        arguments=["-d", rviz_config],
        output="screen",
    )

    return LaunchDescription([
        display_env,
        xauth_env,
        map_arg,
        params_arg,
        odom_source_arg,
        use_agent_arg,
        use_camera_arg,
        use_visual_odom_arg,
        allow_strafe_arg,
        rviz_arg,
        owner_arg,
        motor_arg,
        robot_launch,
        icp_odom_node,
        cmd_vel_bridge,
        nav2_launch,
        rviz_node,
    ])
