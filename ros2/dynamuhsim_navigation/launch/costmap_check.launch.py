"""Inspect Nav2 costmaps and compute paths on an active E05 session."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("dynamuhsim_navigation"))
    params = str(share / "config/nav2_mecanum.yaml")
    planner = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        parameters=[params],
        output="screen",
    )
    controller = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        parameters=[params, {
            "odom_topic": "/wheel/odom",
            "FollowPath.motion_model": "DiffDrive",
            "FollowPath.vy_max": 0.0,
        }],
        remappings=[
            ("cmd_vel", "/e06/check_cmd_vel"),
            ("follow_path", "/e06/check_follow_path"),
        ],
        output="screen",
    )
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_e06",
        parameters=[{
            "autostart": True,
            "node_names": ["planner_server", "controller_server"],
        }],
        output="screen",
    )
    planner_goal = Node(
        package="dynamuhsim_navigation",
        executable="planner_goal_node.py",
        name="planner_goal",
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz_e06",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", str(share / "rviz/costmap_check.rviz")],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="Show the E06.1 RViz view."),
        planner,
        controller,
        lifecycle_manager,
        planner_goal,
        rviz,
    ])
