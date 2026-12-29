"""Supervised 0.5 m NavigateToPose test on an active E05 session. Use navigation.launch.py for real runs."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dynamuhsim_control.cores import pin_cores
from dynamuhsim_control.motion_config import drive_mode_overrides
from dynamuhsim_control.social import social_overrides
from dynamuhsim_control.social_launch import (
    camera_actions, camera_argument, forecaster_actions, horizons, model_veto, social_arguments, social_settings,
)


def launch_nodes(context):
    share = Path(get_package_share_directory("dynamuhsim_navigation"))
    params = [
        str(share / "config/nav2_mecanum.yaml"),
        str(share / "config/first_navigation.yaml"),
    ]
    if LaunchConfiguration("drive_profile").perform(context) == "pwm45":
        params.append(str(share / "config/first_navigation_pwm45.yaml"))
    controller_drive, smoother_drive, bridge_drive = drive_mode_overrides(
        params, LaunchConfiguration("drive_mode").perform(context))
    mode, planning, _, weight = social_settings(context)
    social_drive = (social_overrides(params, controller_drive, weight, planning, model_veto(context), horizons(context))
                    if mode == "mppi" else {})
    controller_output = "/e062/controller_cmd_vel"
    smoothed_output = "/e062/smoothed_cmd_vel"
    collision_output = "/e062/collision_cmd_vel"
    planner = Node(
        package="nav2_planner", executable="planner_server", name="planner_server",
        parameters=params, output="screen",
    )
    controller = Node(
        package="nav2_controller", executable="controller_server", name="controller_server",
        parameters=[*params, controller_drive, social_drive], remappings=[("cmd_vel", controller_output)], output="screen",
    )
    smoother = Node(
        package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
        parameters=[*params, smoother_drive],
        remappings=[("cmd_vel", controller_output), ("cmd_vel_smoothed", smoothed_output)],
        output="screen",
    )
    # Recoveries share the controller topic, so the smoother and collision monitor also limit them.
    behaviors = Node(
        package="nav2_behaviors", executable="behavior_server", name="behavior_server",
        parameters=params, remappings=[("cmd_vel", controller_output)], output="screen",
    )
    collision_monitor = Node(
        package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor",
        parameters=[*params, {"cmd_vel_in_topic": smoothed_output, "cmd_vel_out_topic": collision_output}],
        output="screen",
    )
    navigator = Node(
        package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
        parameters=[*params, {
            "default_nav_to_pose_bt_xml":
                str(Path(__file__).resolve().parents[1] / "config/navigate_with_backoff.xml"),
        }],
        remappings=[("goal_pose", "/e062/unused_goal_pose")],
        output="screen",
    )
    bridge = Node(
        package="dynamuhsim_navigation", executable="cmd_vel_bridge_node.py",
        name="cmd_vel_bridge",
        parameters=[*params, bridge_drive, {
            "in_topic": collision_output,
            "nav_collision_checked": True,
            "out_topic": LaunchConfiguration("motor_cmd_topic"),
            # CommandOwner stays silent by default. motor_cmd_topic is the operator's opt-in.
            "enable_output": True,
            "auto_authorize_nav": True,
        }],
        output="screen",
    )
    manager = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_e062",
        parameters=[{"autostart": True, "node_names": [
            "planner_server", "controller_server", "velocity_smoother", "collision_monitor",
            "behavior_server", "bt_navigator",
        ]}],
        output="screen",
    )
    return [*camera_actions(context), *forecaster_actions(context), planner, controller, smoother,
            collision_monitor, behaviors, navigator, bridge, manager]


def generate_launch_description():
    return LaunchDescription([
        *pin_cores(),
        DeclareLaunchArgument(
            "drive_mode", default_value="mecanum", choices=["mecanum", "diff_drive"],
            description="mecanum (default) may strafe; diff_drive locks the lateral axis.",
        ),
        DeclareLaunchArgument(
            "motor_cmd_topic",
            default_value="/e062/dry_run_motor_cmd_vel",
            choices=["/e062/dry_run_motor_cmd_vel", "/dynamuhsim/cmd_vel"],
            description="Use the physical base topic only during a confirmed, supervised trial.",
        ),
        DeclareLaunchArgument(
            "drive_profile", default_value="pwm45", choices=["limited", "pwm45"],
            description="Use pwm45 (default) to clear the motor dead zone, or limited for <=0.10 m/s dry-run.",
        ),
        *social_arguments(),
        camera_argument(),
        OpaqueFunction(function=launch_nodes),
    ])
