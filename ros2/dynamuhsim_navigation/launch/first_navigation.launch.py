"""Run the first supervised NavigateToPose trial on an active E05 session."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dynamuhsim_control.motion_config import drive_mode_overrides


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
    controller_output = "/e062/controller_cmd_vel"
    smoothed_output = "/e062/smoothed_cmd_vel"
    planner = Node(
        package="nav2_planner", executable="planner_server", name="planner_server",
        parameters=params, output="screen",
    )
    controller = Node(
        package="nav2_controller", executable="controller_server", name="controller_server",
        parameters=[*params, controller_drive], remappings=[("cmd_vel", controller_output)], output="screen",
    )
    smoother = Node(
        package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
        parameters=[*params, smoother_drive],
        remappings=[("cmd_vel", controller_output), ("cmd_vel_smoothed", smoothed_output)],
        output="screen",
    )
    navigator = Node(
        package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
        parameters=[*params, {
            "default_nav_to_pose_bt_xml": str(share / "config/first_navigation.xml"),
        }],
        remappings=[("goal_pose", "/e062/unused_goal_pose")],
        output="screen",
    )
    bridge = Node(
        package="dynamuhsim_navigation", executable="cmd_vel_bridge_node.py",
        name="cmd_vel_bridge",
        parameters=[*params, bridge_drive, {"in_topic": smoothed_output,
                              "out_topic": LaunchConfiguration("motor_cmd_topic")}],
        output="screen",
    )
    manager = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_e062",
        parameters=[{"autostart": True, "node_names": [
            "planner_server", "controller_server", "velocity_smoother", "bt_navigator",
        ]}],
        output="screen",
    )
    return [planner, controller, smoother, navigator, bridge, manager]


def generate_launch_description():
    return LaunchDescription([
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
        OpaqueFunction(function=launch_nodes),
    ])
