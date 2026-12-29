"""Launch interactive RViz Nav2 (planner, MPPI, behaviors, replanning BT) on an active E05 session."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dynamuhsim_control.cores import pin_cores
from dynamuhsim_control.motion_config import drive_mode_overrides
from dynamuhsim_control.social import social_overrides
from dynamuhsim_control.social_launch import (
    camera_actions, camera_argument, forecaster_actions, horizons, model_veto, social_arguments, social_settings,
)


def _nav_nodes_setup(context, *args, **kwargs):
    share = Path(get_package_share_directory("dynamuhsim_navigation"))
    use_depth = LaunchConfiguration("use_depth_costmap").perform(context).lower() == "true"
    params = [
        str(share / "config/nav2_mecanum.yaml"),
        str(share / "config/rviz_navigation.yaml"),
    ]
    if use_depth:
        params.append(str(share / "config/depth_voxel_costmap.yaml"))
    controller_drive, smoother_drive, bridge_drive = drive_mode_overrides(
        params, LaunchConfiguration("drive_mode").perform(context))
    mode, planning, _, weight = social_settings(context)
    social_drive = (social_overrides(params, controller_drive, weight, planning, model_veto(context), horizons(context))
                    if mode == "mppi" else {})
    controller_output = "/nav_rviz/controller_cmd_vel"
    smoothed_output = "/nav_rviz/smoothed_cmd_vel"
    collision_output = "/nav_rviz/collision_cmd_vel"

    planner = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        parameters=params,
        output="screen",
    )
    controller = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        parameters=[*params, controller_drive, social_drive],
        remappings=[("cmd_vel", controller_output)],
        output="screen",
    )
    smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        parameters=[*params, smoother_drive],
        remappings=[("cmd_vel", controller_output), ("cmd_vel_smoothed", smoothed_output)],
        output="screen",
    )
    behaviors = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        parameters=params,
        remappings=[("cmd_vel", smoothed_output)],
        output="screen",
    )
    navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        parameters=[*params, {
            "default_nav_to_pose_bt_xml":
                str(Path(__file__).resolve().parents[1] / "config/navigate_with_backoff.xml"),
        }],
        output="screen",
    )
    collision_monitor = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        name="collision_monitor",
        parameters=params,
        output="screen",
    )
    bridge = Node(
        package="dynamuhsim_navigation",
        executable="cmd_vel_bridge_node.py",
        name="cmd_vel_bridge",
        condition=UnlessCondition(LaunchConfiguration("external_command_owner")),
        parameters=[*params, bridge_drive, {
            "in_topic": collision_output,
            "nav_collision_checked": True,
            "out_topic": LaunchConfiguration("motor_cmd_topic"),
            "enable_output": True,
            "auto_authorize_nav": True,
        }],
        output="screen",
    )
    manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_nav_rviz",
        parameters=[{"autostart": True, "node_names": [
            "planner_server",
            "controller_server",
            "velocity_smoother",
            "collision_monitor",
            "behavior_server",
            "bt_navigator",
        ]}],
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz_nav2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", str(share / "rviz/nav2.rviz")],
        output="screen",
    )
    return [*camera_actions(context), *forecaster_actions(context), planner, controller, smoother,
            collision_monitor, behaviors, navigator, bridge, manager, rviz]


def generate_launch_description():
    return LaunchDescription([
        *pin_cores(),
        DeclareLaunchArgument(
            "drive_mode", default_value="mecanum", choices=["mecanum", "diff_drive"],
            description="mecanum (default) may strafe; diff_drive locks the lateral axis.",
        ),
        DeclareLaunchArgument(
            "motor_cmd_topic",
            default_value="/e063/dry_run_motor_cmd_vel",
            choices=["/e063/dry_run_motor_cmd_vel", "/dynamuhsim/cmd_vel"],
            description="Set /dynamuhsim/cmd_vel only when robot lane is clear and supervised.",
        ),
        DeclareLaunchArgument(
            "external_command_owner",
            default_value="false",
            description="True when native Website bridge owns the sole motor output.",
        ),
        DeclareLaunchArgument(
            "use_depth_costmap",
            default_value="false",
            description="Enable E08.2 VoxelLayer in local_costmap using /camera/obstacles_cloud.",
        ),
        *social_arguments(),
        # localization.launch.py already starts the camera for the depth costmap.
        camera_argument(unless=LaunchConfiguration("use_depth_costmap")),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=_nav_nodes_setup),
    ])
