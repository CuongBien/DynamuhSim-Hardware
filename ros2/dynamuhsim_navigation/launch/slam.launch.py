#!/usr/bin/python3
"""Launch SLAM Toolbox for DynamuhSim with optional 8m scan filter and traversability safety."""

import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from dynamuhsim_control.motion_config import resolve_drive_mode
from dynamuhsim_control.ros_node import load_control_owner_config
from dynamuhsim_control.semantic_map import SemanticMap, map_name_for_rooms


def _slam_setup(context, *args, **kwargs):
    slam_share = get_package_share_directory("slam_toolbox")
    params_path = os.path.expanduser(LaunchConfiguration("slam_params_file").perform(context))
    filter_scan = LaunchConfiguration("use_slam_scan_filter").perform(context).lower() == "true"
    use_safety = LaunchConfiguration("use_traversability_safety").perform(context).lower() == "true"

    cleanup = []
    actions = []
    if filter_scan:
        with open(params_path, "r", encoding="utf-8") as handle:
            slam_cfg = yaml.safe_load(handle) or {}
        slam_params = slam_cfg.setdefault("slam_toolbox", {}).setdefault("ros__parameters", {})
        slam_params["scan_topic"] = "/scan_slam"
        runtime_dir = tempfile.TemporaryDirectory(prefix="dynamuhsim_slam_")
        params_path = str(Path(runtime_dir.name) / "slam_toolbox.yaml")
        Path(params_path).write_text(yaml.safe_dump(slam_cfg, sort_keys=False), encoding="utf-8")

        def _cleanup_dir(_ctx):
            runtime_dir.cleanup()
            return []

        cleanup.append(RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=_cleanup_dir)],
        )))

    actions.append(GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "online_async_launch.py")),
                launch_arguments={
                    "use_sim_time": "false",
                    "slam_params_file": params_path,
                }.items(),
            )
        ],
        scoped=True,
    ))

    if use_safety:
        cm_cfg = {
            "collision_monitor": {
                "ros__parameters": {
                    "use_sim_time": False,
                    "enable_stamped_cmd_vel": True,
                    "base_frame_id": "base_footprint",
                    "odom_frame_id": "odom",
                    "cmd_vel_in_topic": "/traversability/velocity_limit",
                    "cmd_vel_out_topic": "/traversability/collision_checked",
                    "state_topic": "collision_monitor_state",
                    "transform_tolerance": 0.5,
                    "source_timeout": 1.5,
                    "base_shift_correction": True,
                    "stop_pub_timeout": 1.0,
                    "polygons": ["FootprintApproach"],
                    "FootprintApproach": {
                        "type": "polygon",
                        "action_type": "approach",
                        "points": "[[0.1475, 0.130], [0.1475, -0.130], [-0.1475, -0.130], [-0.1475, 0.130]]",
                        "time_before_collision": 0.35,
                        "simulation_time_step": 0.1,
                        "min_points": 8,
                        "visualize": False,
                        "enabled": True,
                    },
                    "observation_sources": ["scan", "depth_points"],
                    "scan": {
                        "type": "scan",
                        "topic": "/scan",
                        "min_height": 0.0,
                        "max_height": 2.0,
                        "enabled": True,
                    },
                    "depth_points": {
                        "type": "pointcloud",
                        "topic": "/camera/obstacles_cloud",
                        "min_range": 0.15,
                        "min_height": 0.05,
                        "max_height": 0.32,
                        "enabled": True,
                    },
                }
            }
        }
        cm_dir = tempfile.TemporaryDirectory(prefix="dynamuhsim_slam_cm_")
        cm_path = str(Path(cm_dir.name) / "collision_monitor.yaml")
        Path(cm_path).write_text(yaml.safe_dump(cm_cfg, sort_keys=False), encoding="utf-8")

        def _cleanup_cm(_ctx):
            cm_dir.cleanup()
            return []

        cleanup.append(RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=_cleanup_cm)],
        )))
        actions.append(Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            parameters=[cm_path],
            output="screen",
        ))
        actions.append(Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_collision",
            parameters=[{
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["collision_monitor"],
            }],
            output="screen",
        ))

    return [*cleanup, *actions]


def _semantic_map_setup(context, *args, **kwargs):
    """Optional E10 semantic room marking: enabled by a non-empty rooms_file."""
    rooms_file = LaunchConfiguration("rooms_file").perform(context).strip()
    if not rooms_file:
        return []
    rooms_file = str(Path(os.path.expanduser(rooms_file)).resolve())
    SemanticMap.load_or_new(rooms_file, map_name_for_rooms(rooms_file))
    return [
        LogInfo(msg=f"Semantic room marking ON -> {rooms_file}. "
                    "Run: ros2 run dynamuhsim_navigation mark_room.py"),
        Node(
            package="dynamuhsim_navigation",
            executable="room_marker_node.py",
            name="room_marker_node",
            parameters=[{"rooms_file": rooms_file, "mode": "edit",
                         "frame_id": "map", "base_frame": "base_footprint"}],
            output="screen",
        ),
    ]


def _validate_drive_mode(context):
    mode = LaunchConfiguration("drive_mode").perform(context)
    resolve_drive_mode(mode, LaunchConfiguration("allow_strafe").perform(context).lower() == "true")
    return [LogInfo(msg=f"Drive mode: {mode}")]


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    bringup_share = get_package_share_directory("dynamuhsim_bringup")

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
    use_slam_scan_filter_arg = DeclareLaunchArgument(
        "use_slam_scan_filter",
        default_value="true",
        choices=["true", "false"],
        description="Filter /scan -> /scan_slam (8m max) for SLAM Toolbox while preserving raw /scan for safety.",
    )
    use_camera_arg = DeclareLaunchArgument("use_camera", default_value="false")
    depth_arg = DeclareLaunchArgument(
        "use_depth_costmap", default_value="false", description="Run the E08.2 raw-depth obstacle pipeline.",
    )
    use_traversability_safety_arg = DeclareLaunchArgument(
        "use_traversability_safety", default_value="false", choices=["true", "false"],
        description="Enable GroundMemory + TraversabilitySupervisor + CollisionMonitor on motor commands.",
    )
    traversability_strict_arg = DeclareLaunchArgument(
        "traversability_strict", default_value="false", choices=["true", "false"],
        description="Block newly swept unknown floor. false allows a reduced CAUTION command.",
    )
    use_visual_odom_arg = DeclareLaunchArgument(
        "use_visual_odom",
        default_value="false",
        description="Fuse /visual/odom_validated (vx, vy) into EKF when odom_source:=wheel_ekf.",
    )
    drive_mode_arg = DeclareLaunchArgument(
        "drive_mode",
        default_value=PythonExpression([
            "'diff_drive' if '", LaunchConfiguration("allow_strafe", default="true"),
            "'.lower() == 'false' else 'mecanum'",
        ]),
        choices=["mecanum", "diff_drive"],
        description="mecanum (default) may strafe; diff_drive locks the lateral axis.",
    )
    allow_strafe_arg = DeclareLaunchArgument(
        "allow_strafe",
        default_value=PythonExpression([
            "'true' if '", LaunchConfiguration("drive_mode"), "' == 'mecanum' else 'false'",
        ]),
        description="Legacy flag, inferred from drive_mode. Explicit values must agree with drive_mode.",
    )
    owner_arg = DeclareLaunchArgument("external_command_owner", default_value="false")
    motor_arg = DeclareLaunchArgument("enable_motor_output", default_value="false")
    auto_nav_arg = DeclareLaunchArgument("auto_authorize_nav", default_value="false", choices=["true", "false"])
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true")
    slam_params_file_arg = DeclareLaunchArgument(
        "slam_params_file",
        default_value=default_slam_params,
        description="Full path to the slam_toolbox parameters YAML file.",
    )

    rooms_file_arg = DeclareLaunchArgument(
        "rooms_file",
        default_value="",
        description="Semantic rooms YAML to create/extend while mapping (e.g. ~/maps/corridor_new_rooms.yaml). "
                    "Empty disables room marking.",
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

    use_supervisor = LaunchConfiguration("use_traversability_safety")
    need_depth = PythonExpression([
        "'", LaunchConfiguration("use_depth_costmap"), "'.lower() == 'true' or '", use_supervisor, "'.lower() == 'true'"
    ])
    need_camera = PythonExpression([
        "'true' if ('", LaunchConfiguration("use_camera"), "'.lower() == 'true' or ", need_depth, ") else 'false'"
    ])
    align_depth = PythonExpression([
        "'", enable_visual_odom, "' == 'true' or not (", need_depth, ")"
    ])

    depth_filter = Node(
        package="dynamuhsim_navigation", executable="rgbd_obstacle_cloud_node",
        name="rgbd_obstacle_cloud_node", condition=IfCondition(need_depth),
        parameters=[
            os.path.join(nav_share, "config", "rgbd_obstacle_cloud.yaml"),
            {"enable_ground_grid": ParameterValue(use_supervisor, value_type=bool)},
        ], output="screen",
    )

    scan_filter = Node(
        package="dynamuhsim_navigation",
        executable="scan_range_filter_node.py",
        name="scan_range_filter_node",
        condition=IfCondition(LaunchConfiguration("use_slam_scan_filter")),
        parameters=[{
            "in_topic": "/scan",
            "out_topic": "/scan_slam",
            "min_range_m": 0.12,
            "max_range_m": 8.0,
            "use_nan": True,
        }],
        output="screen",
    )

    robot_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "robot.launch.py")),
                launch_arguments={
                    "use_agent": LaunchConfiguration("use_agent"),
                    "use_lidar": LaunchConfiguration("use_lidar"),
                    "use_camera": need_camera,
                    "enable_camera_pointcloud": "false",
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

    cmd_mux = Node(
        package="dynamuhsim_navigation",
        executable="cmd_mux_node.py",
        parameters=[{
            "website_topic": "/cmd_vel_web",
            "teleop_topic": "/cmd_vel",
            "teleop_alt_topic": "/cmd_vel_teleop",
            "nav_topic": "/cmd_vel_smoothed",
            "out_topic": "/cmd_vel_mux",
        }],
        output="screen",
    )

    control_owner_defaults = load_control_owner_config(os.path.join(nav_share, "config", "control_owner.yaml"))

    cmd_vel_bridge = Node(
        package="dynamuhsim_navigation",
        executable="cmd_vel_bridge_node.py",
        condition=UnlessCondition(LaunchConfiguration("external_command_owner")),
        parameters=[control_owner_defaults, {
            "in_topic": "/cmd_vel_mux",
            "out_topic": "/dynamuhsim/cmd_vel",
            "allow_strafe": LaunchConfiguration("allow_strafe"),
            "enable_output": LaunchConfiguration("enable_motor_output"),
            "auto_authorize_nav": ParameterValue(LaunchConfiguration("auto_authorize_nav"), value_type=bool),
            "enable_traversability_supervisor": ParameterValue(use_supervisor, value_type=bool),
            "traversability.strict": ParameterValue(LaunchConfiguration("traversability_strict"), value_type=bool),
            "traversability.odom_topic": PythonExpression([
                "'/odometry/filtered' if ", use_wheel_ekf, " else '/odom'",
            ]),
        }],
        output="screen",
    )

    slam_and_safety = OpaqueFunction(function=_slam_setup)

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
        use_slam_scan_filter_arg,
        use_camera_arg,
        depth_arg,
        use_traversability_safety_arg,
        traversability_strict_arg,
        use_visual_odom_arg,
        drive_mode_arg,
        allow_strafe_arg,
        OpaqueFunction(function=_validate_drive_mode),
        owner_arg,
        motor_arg,
        auto_nav_arg,
        rviz_arg,
        slam_params_file_arg,
        rooms_file_arg,
        OpaqueFunction(function=_semantic_map_setup),
        robot_launch,
        depth_filter,
        scan_filter,
        icp_odom_node,
        cmd_mux,
        cmd_vel_bridge,
        slam_and_safety,
        rviz_node,
    ])
