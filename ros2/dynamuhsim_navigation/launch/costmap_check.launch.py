"""Inspect Nav2 costmaps and compute paths on an active E05 session."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dynamuhsim_control.motion_config import drive_mode_overrides


def _nodes_setup(context, *args, **kwargs):
    share = Path(get_package_share_directory("dynamuhsim_navigation"))
    use_depth = LaunchConfiguration("use_depth_costmap").perform(context).lower() == "true"
    controller_params = [str(share / "config/nav2_mecanum.yaml")]
    if use_depth:
        controller_params.append(str(share / "config/depth_voxel_costmap.yaml"))
    controller_drive, _, _ = drive_mode_overrides(
        controller_params, LaunchConfiguration("drive_mode").perform(context))
    controller_params.append({"odom_topic": "/wheel/odom", **controller_drive})

    planner = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        parameters=[str(share / "config/nav2_mecanum.yaml")],
        output="screen",
    )
    controller = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        parameters=controller_params,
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
    return [planner, controller, lifecycle_manager, planner_goal, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "drive_mode", default_value="mecanum", choices=["mecanum", "diff_drive"],
            description="Motion model used by the dry-run controller check.",
        ),
        DeclareLaunchArgument("rviz", default_value="true", description="Show the E06.1 RViz view."),
        DeclareLaunchArgument("use_depth_costmap", default_value="false", description="Enable E08.2 VoxelLayer."),
        OpaqueFunction(function=_nodes_setup),
    ])
