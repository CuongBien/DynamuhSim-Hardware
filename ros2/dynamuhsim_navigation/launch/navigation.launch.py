#!/usr/bin/python3
"""Launch Nav2 corridor/room navigation for DynamuhSim (LiDAR ICP odom by default, or wheel+EKF)."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _deep_merge(base: dict, overlay: dict) -> dict:
    merged = dict(base)
    for key, val in overlay.items():
        if isinstance(val, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = val
    return merged


def _nav2_bringup_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    nav2_share = get_package_share_directory("nav2_bringup")
    params_path = os.path.expanduser(LaunchConfiguration("nav2_params_file").perform(context))
    use_depth = LaunchConfiguration("use_depth_costmap").perform(context).lower() == "true"

    if use_depth:
        overlay_path = os.path.join(nav_share, "config", "depth_voxel_costmap.yaml")
        with open(params_path, "r", encoding="utf-8") as handle:
            base_cfg = yaml.safe_load(handle) or {}
        with open(overlay_path, "r", encoding="utf-8") as handle:
            overlay_cfg = yaml.safe_load(handle) or {}
        merged_path = "/tmp/dynamuhsim_nav2_depth_params.yaml"
        with open(merged_path, "w", encoding="utf-8") as handle:
            yaml.safe_dump(_deep_merge(base_cfg, overlay_cfg), handle, sort_keys=False)
        params_path = merged_path

    return [
        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(nav2_share, "launch", "bringup_launch.py")),
                    launch_arguments={
                        "slam": "False",
                        "map": LaunchConfiguration("map"),
                        "use_sim_time": "false",
                        "params_file": params_path,
                        "autostart": "true",
                        "use_composition": "False",
                    }.items(),
                )
            ],
            scoped=True,
        )
    ]


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    bringup_share = get_package_share_directory("dynamuhsim_bringup")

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
    use_depth_costmap_arg = DeclareLaunchArgument(
        "use_depth_costmap",
        default_value="false",
        description="Enable E08.2 D435i PCL obstacle pipeline + Nav2 VoxelLayer in local_costmap.",
    )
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

    need_camera = PythonExpression([
        "'true' if ('", LaunchConfiguration("use_camera"), "'.lower() == 'true' or '",
        LaunchConfiguration("use_depth_costmap"), "'.lower() == 'true') else 'false'"
    ])

    robot_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "robot.launch.py")),
                launch_arguments={
                    "use_agent": LaunchConfiguration("use_agent"),
                    "use_lidar": "true",
                    "use_camera": need_camera,
                    "enable_camera_pointcloud": "false",
                    "align_camera_depth": enable_visual_odom,
                    "use_visual_odom": enable_visual_odom,
                    "use_odom": use_wheel_ekf,
                    "use_ekf": use_wheel_ekf,
                    "rviz": "false",
                }.items(),
            )
        ],
        scoped=True,
    )

    depth_cloud_filter = Node(
        package="dynamuhsim_navigation",
        executable="rgbd_obstacle_cloud_node",
        name="rgbd_obstacle_cloud_node",
        condition=IfCondition(LaunchConfiguration("use_depth_costmap")),
        parameters=[os.path.join(nav_share, "config", "rgbd_obstacle_cloud.yaml")],
        output="screen",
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

    nav2_launch = OpaqueFunction(function=_nav2_bringup_setup)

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
        use_depth_costmap_arg,
        use_visual_odom_arg,
        allow_strafe_arg,
        rviz_arg,
        owner_arg,
        motor_arg,
        robot_launch,
        depth_cloud_filter,
        icp_odom_node,
        cmd_vel_bridge,
        nav2_launch,
        rviz_node,
    ])
