#!/usr/bin/python3
"""Launch SLAM Toolbox for DynamuhSim (LiDAR-only ICP odometry by default, or wheel+EKF)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    bringup_share = get_package_share_directory("dynamuhsim_bringup")
    slam_share = get_package_share_directory("slam_toolbox")

    icp_params = os.path.join(nav_share, "config", "icp_odom.yaml")
    default_slam_params = os.path.join(nav_share, "config", "slam_toolbox.yaml")
    rviz_config = os.path.join(nav_share, "rviz", "slam.rviz")

    display_env = SetEnvironmentVariable(
        name="DISPLAY", value=os.environ.get("DISPLAY", ":1")
    )
    xauth_env = SetEnvironmentVariable(
        name="XAUTHORITY",
        value=os.environ.get("XAUTHORITY", f"/run/user/{os.getuid()}/gdm/Xauthority"),
    )

    odom_source_arg = DeclareLaunchArgument(
        "odom_source",
        default_value="lidar",
        choices=["lidar", "wheel_ekf", "adaptive"],
        description="Odometry source. wheel_ekf runs D1 in shadow; adaptive opts in to D1 authority.",
    )
    use_agent_arg = DeclareLaunchArgument("use_agent", default_value="false")
    use_lidar_arg = DeclareLaunchArgument(
        "use_lidar", default_value="true", description="Start the C1 driver; false uses an existing /scan publisher.",
    )
    use_camera_arg = DeclareLaunchArgument("use_camera", default_value="false")
    depth_arg = DeclareLaunchArgument(
        "use_depth_costmap", default_value="false", description="Run the E08.2 raw-depth obstacle pipeline.",
    )
    use_visual_odom_arg = DeclareLaunchArgument(
        "use_visual_odom",
        default_value="false",
        description="Fuse /visual/odom_validated (vx, vy) into EKF when odom_source:=wheel_ekf.",
    )
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true")
    slam_params_file_arg = DeclareLaunchArgument(
        "slam_params_file",
        default_value=default_slam_params,
        description="Full path to the slam_toolbox parameters YAML file.",
    )

    use_wheel_ekf = PythonExpression(["'", LaunchConfiguration("odom_source"), "' in ('wheel_ekf', 'adaptive')"])
    adaptive_mode = PythonExpression([
        "'active' if '", LaunchConfiguration("odom_source"), "' == 'adaptive' else 'shadow'"
    ])
    use_lidar_odom = PythonExpression(["'", LaunchConfiguration("odom_source"), "' == 'lidar'"])
    enable_visual_odom = PythonExpression([
        "'true' if ('", LaunchConfiguration("odom_source"), "' == 'wheel_ekf' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() == 'true') else 'false'"
    ])

    need_camera = PythonExpression([
        "'", LaunchConfiguration("use_camera"), "'.lower() == 'true' or '",
        LaunchConfiguration("use_depth_costmap"), "'.lower() == 'true'"
    ])
    align_depth = PythonExpression([
        "'", enable_visual_odom, "' == 'true' or '", LaunchConfiguration("use_depth_costmap"), "'.lower() != 'true'"
    ])
    depth_filter = Node(
        package="dynamuhsim_navigation", executable="rgbd_obstacle_cloud_node",
        name="rgbd_obstacle_cloud_node", condition=IfCondition(LaunchConfiguration("use_depth_costmap")),
        parameters=[os.path.join(nav_share, "config", "rgbd_obstacle_cloud.yaml")], output="screen",
    )

    robot_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "robot.launch.py")),
                launch_arguments={
                    "use_agent": LaunchConfiguration("use_agent"),
                    "use_lidar": LaunchConfiguration("use_lidar"),
                    "use_camera": need_camera,
                    "align_camera_depth": align_depth,
                    "use_visual_odom": enable_visual_odom,
                    "use_odom": use_wheel_ekf,
                    "use_ekf": use_wheel_ekf,
                    "adaptive_odom_mode": adaptive_mode,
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

    slam_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "online_async_launch.py")),
                launch_arguments={
                    "use_sim_time": "false",
                    "slam_params_file": LaunchConfiguration("slam_params_file"),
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
        odom_source_arg,
        use_agent_arg,
        use_lidar_arg,
        use_camera_arg,
        depth_arg,
        use_visual_odom_arg,
        rviz_arg,
        slam_params_file_arg,
        robot_launch,
        depth_filter,
        icp_odom_node,
        slam_launch,
        rviz_node,
    ])
