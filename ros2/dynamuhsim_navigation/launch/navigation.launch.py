#!/usr/bin/python3
"""Launch Nav2 corridor/room navigation for DynamuhSim (LiDAR ICP odom by default, or wheel+EKF)."""

import os
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from dynamuhsim_control.keepout import (
    INFO_TOPIC, MASK_TOPIC, add_keepout_filters, validate_mask, write_neutral_keepout_mask,
)
from dynamuhsim_control.ros_node import load_control_owner_config
from dynamuhsim_control.motion_config import apply_flat_floor_limits, apply_strafe_policy, resolve_drive_mode
from dynamuhsim_control.social import add_social_critic
from dynamuhsim_control.semantic_map import rooms_path_for_map, validate_rooms_file


def _navigation_network(context):
    """Keep local navigation independent of DHCP, including the native DDS agent."""
    env = context.environment
    # Jazzy setup.bash exports SUBNET even on a clean shell. LAN is opt-in.
    if (env.get("DYNAMUHSIM_DDS_MODE") == "inherit"
            or env.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "") not in ("", "LOCALHOST", "SUBNET")
            or env.get("ROS_LOCALHOST_ONLY", "")
            or env.get("RMW_IMPLEMENTATION", "") not in ("", "rmw_fastrtps_cpp", "rmw_fastrtps_dynamic_cpp")
            or any(env.get(key) for key in (
                "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "FASTDDS_DEFAULT_PROFILES_FILE",
                "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
            ))):
        return [LogInfo(msg="Nav2 DDS: keeping explicit ROS/DDS environment")]

    profile = Path(__file__).resolve().parents[1] / "config" / "fastdds_local.xml"
    if not profile.is_file():
        raise RuntimeError(f"Missing local Fast DDS profile: {profile}. Rebuild dynamuhsim_navigation.")
    # Jazzy LOCALHOST adds its own unrestricted UDP transport. Let XML configure
    # both discovery and data sockets, also for non-rcl participants.
    return [
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SYSTEM_DEFAULT"),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(profile)),
        LogInfo(msg="Nav2 DDS: local shared memory and 127.0.0.1 only"),
    ]


def _deep_merge(base: dict, overlay: dict) -> dict:
    merged = dict(base)
    for key, val in overlay.items():
        if isinstance(val, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = val
    return merged


def _validate_keepout(context):
    requested = LaunchConfiguration("keepout_mask", default="").perform(context)
    if requested:
        context.launch_configurations["keepout_mask"] = validate_mask(requested)
    return []


def _semantic_rooms_setup(context):
    """E10: show semantic rooms and allow click-to-go. rooms_file:=auto picks <map>_rooms.yaml."""
    requested = LaunchConfiguration("rooms_file").perform(context).strip()
    map_yaml = os.path.expanduser(LaunchConfiguration("map").perform(context))
    if requested.lower() in ("", "none", "false"):
        return []
    if requested.lower() == "auto":
        requested = rooms_path_for_map(map_yaml)
        if not Path(requested).exists():
            return [LogInfo(msg=f"No semantic rooms file next to the map ({requested}); room goals disabled.")]
    rooms_file, warnings = validate_rooms_file(requested, map_yaml)
    actions = [LogInfo(msg=f"WARNING semantic rooms: {text}") for text in warnings]
    actions.append(LogInfo(msg=f"Semantic rooms: {rooms_file}. "
                               "Click a room in RViz or run: ros2 run dynamuhsim_navigation navigate_to_room.py"))
    actions.append(Node(
        package="dynamuhsim_navigation",
        executable="room_marker_node.py",
        name="room_marker_node",
        parameters=[{"rooms_file": rooms_file, "map_yaml": map_yaml, "mode": "navigate", "frame_id": "map"}],
        output="screen",
    ))
    return actions


def _goal_snapshot_setup(context):
    """Reach goal -> one photo -> web server (room recognition runs on the server)."""
    if LaunchConfiguration("use_goal_snapshot").perform(context).lower() != "true":
        return []
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    overrides = {"map_name": Path(LaunchConfiguration("map").perform(context)).name}
    url = LaunchConfiguration("snapshot_upload_url").perform(context).strip()
    if url:
        overrides["upload_url"] = url
    return [Node(
        package="dynamuhsim_navigation",
        executable="goal_snapshot_node.py",
        name="goal_snapshot_node",
        parameters=[os.path.join(nav_share, "config", "goal_snapshot.yaml"), overrides],
        output="screen",
    )]


def _validate_command_owner(context):
    from launch.actions import LogInfo
    supervisor = LaunchConfiguration("use_traversability_safety").perform(context).lower() == "true"
    external = LaunchConfiguration("external_command_owner").perform(context).lower() == "true"
    if supervisor and external:
        return [LogInfo(
            msg="External Website CommandOwner active: ensure PBL6_ENABLE_TRAVERSABILITY_SUPERVISOR=true "
                "routes through /traversability/velocity_limit -> CollisionMonitor -> /dynamuhsim/cmd_vel"
        )]
    return []


def _align_camera_depth(enable_visual_odom):
    return PythonExpression([
        "'true' if '", enable_visual_odom, "' == 'true' or ('",
        LaunchConfiguration("social_mode"), "' != 'off' and '",
        LaunchConfiguration("social_source"), "' in ('yolo_rgbd', 'fused')) else 'false'",
    ])


def _validate_drive_mode(context):
    mode = LaunchConfiguration("drive_mode").perform(context)
    resolve_drive_mode(mode, LaunchConfiguration("allow_strafe").perform(context).lower() == "true")
    return [LogInfo(msg=f"Drive mode: {mode}; MPPI {'Omni' if mode == 'mecanum' else 'DiffDrive'}; "
                        f"social mode: {LaunchConfiguration('social_mode').perform(context)}")]


def _keepout_servers(mask):
    return [
        Node(package="nav2_map_server", executable="map_server", name="keepout_mask_server",
             parameters=[{"yaml_filename": mask, "topic_name": MASK_TOPIC, "frame_id": "map"}]),
        Node(package="nav2_map_server", executable="costmap_filter_info_server",
             name="keepout_filter_info_server",
             parameters=[{"type": 0, "filter_info_topic": INFO_TOPIC,
                          "mask_topic": MASK_TOPIC, "base": 0.0, "multiplier": 1.0}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_keepout", parameters=[{
                 "autostart": True, "node_names": ["keepout_mask_server", "keepout_filter_info_server"],
             }]),
    ]


def _nav2_bringup_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    nav2_share = get_package_share_directory("nav2_bringup")
    params_path = os.path.expanduser(LaunchConfiguration("nav2_params_file").perform(context))
    use_traversability = LaunchConfiguration(
        "use_traversability_costmap", default="false"
    ).perform(context).lower() == "true"
    supervisor = LaunchConfiguration(
        "use_traversability_safety", default="false"
    ).perform(context).lower() == "true"
    flat_floor_demo = LaunchConfiguration("flat_floor_demo", default="false").perform(context) == "true"
    external_owner = LaunchConfiguration("external_command_owner", default="false").perform(context).lower() == "true"
    if flat_floor_demo and (not use_traversability or not supervisor or external_owner):
        raise ValueError("flat_floor_demo requires the local CommandOwner, traversability costmap, and supervisor.")
    use_depth = (
        use_traversability or supervisor
        or LaunchConfiguration("use_depth_costmap").perform(context).lower() == "true"
    )

    wheel_ekf = LaunchConfiguration("odom_source").perform(context) in ("wheel_ekf", "adaptive")
    mask = LaunchConfiguration("keepout_mask", default="").perform(context)
    with open(params_path, "r", encoding="utf-8") as handle:
        base_cfg = yaml.safe_load(handle) or {}
    overlays = []
    if use_depth:
        overlays.append("depth_voxel_costmap.yaml")
    if use_traversability:
        overlays.append("traversability_costmap.yaml")
    for filename in overlays:
        overlay_path = os.path.join(nav_share, "config", filename)
        with open(overlay_path, "r", encoding="utf-8") as handle:
            base_cfg = _deep_merge(base_cfg, yaml.safe_load(handle) or {})
    apply_strafe_policy(
        base_cfg, LaunchConfiguration("allow_strafe").perform(context).lower() == "true",
    )
    if flat_floor_demo:
        apply_flat_floor_limits(base_cfg)
    if wheel_ekf:
        for node_name in ("controller_server", "bt_navigator", "velocity_smoother"):
            params = base_cfg.setdefault(node_name, {}).setdefault("ros__parameters", {})
            params["odom_topic"] = "/odometry/filtered"
    monitor = base_cfg.setdefault("collision_monitor", {}).setdefault("ros__parameters", {})
    if supervisor:
        monitor.update(
            enable_stamped_cmd_vel=True,
            cmd_vel_in_topic="/traversability/velocity_limit",
            cmd_vel_out_topic="/traversability/collision_checked",
        )
    else:
        monitor.update(
            enable_stamped_cmd_vel=False,
            cmd_vel_in_topic="/cmd_vel_smoothed",
            cmd_vel_out_topic="/cmd_vel_nav_checked",
        )
    if mask:
        add_keepout_filters(base_cfg)
    social_actions = []
    mode = LaunchConfiguration("social_mode", default="off").perform(context)
    if mode in ("shadow", "mppi"):
        if mode == "mppi":
            add_social_critic(base_cfg, LaunchConfiguration("social_weight", default="6.0").perform(context))
        social_share = get_package_share_directory("mecanum_social_grid")
        social_actions.append(GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(social_share, "launch", "social_depth.launch.py")),
                launch_arguments={
                    "social_mode": mode,
                    "social_source": LaunchConfiguration("social_source"),
                    "social_start_yolo": LaunchConfiguration("social_start_yolo"),
                    "yolo_engine_path": LaunchConfiguration("yolo_engine_path"),
                    "social_backend": LaunchConfiguration("social_backend", default="tensorrt"),
                    "use_sim_time": "false",
                    "rviz": "false",
                }.items(),
            )
        ]))
    runtime_config = tempfile.TemporaryDirectory(prefix="dynamuhsim_nav2_")
    directory = Path(runtime_config.name)
    if mask and use_traversability:
        mask = write_neutral_keepout_mask(mask, directory)
    params_path = str(directory / "nav2.yaml")
    Path(params_path).write_text(yaml.safe_dump(base_cfg, sort_keys=False), encoding="utf-8")

    rviz_actions = []
    if LaunchConfiguration("rviz", default="false").perform(context).lower() == "true":
        rviz_config = Path(nav_share) / "rviz" / "nav2.rviz"
        if mode in ("shadow", "mppi"):
            social_rviz = Path(social_share) / "rviz" / "social_depth.rviz"
            config = yaml.safe_load(rviz_config.read_text(encoding="utf-8"))
            manager = config["Visualization Manager"]
            social = yaml.safe_load(social_rviz.read_text(encoding="utf-8"))["Visualization Manager"]
            # Keep Nav2's map frame and display settings when adding AI topics.
            nav_topics = {display.get("Topic", {}).get("Value") for display in manager["Displays"]}
            manager["Displays"].extend(
                display for display in social["Displays"]
                if "Topic" in display and display["Topic"]["Value"] not in nav_topics
            )
            manager["Global Options"]["Frame Rate"] = social["Global Options"]["Frame Rate"]
            rviz_config = directory / "social_navigation.rviz"
            rviz_config.write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8")
        rviz_actions.append(Node(
            package="rviz2", executable="rviz2", name="rviz2",
            arguments=["-d", str(rviz_config)], output="screen",
        ))

    def remove_runtime_config(_context):
        runtime_config.cleanup()
        return []

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_runtime_config)])),
        *social_actions,
        *(_keepout_servers(mask) if mask else []),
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
        ),
        *rviz_actions,
    ]


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    bringup_share = get_package_share_directory("dynamuhsim_bringup")

    default_map = os.path.join(nav_share, "maps", "room.yaml")
    default_params = os.path.join(nav_share, "config", "nav2_mecanum.yaml")
    icp_params = os.path.join(nav_share, "config", "icp_odom.yaml")

    display_env = SetEnvironmentVariable(
        name="DISPLAY", value=os.environ.get("DISPLAY", ":1")
    )
    xauth_env = SetEnvironmentVariable(
        name="XAUTHORITY",
        value=os.environ.get("XAUTHORITY", f"/run/user/{os.getuid()}/gdm/Xauthority"),
    )

    map_arg = DeclareLaunchArgument("map", default_value=default_map)
    params_arg = DeclareLaunchArgument("nav2_params_file", default_value=default_params)
    keepout_arg = DeclareLaunchArgument(
        "keepout_mask", default_value="",
        description="Path to the surveyed binary keepout mask YAML in the existing map frame.",
    )
    rooms_file_arg = DeclareLaunchArgument(
        "rooms_file", default_value="auto",
        description="Semantic rooms YAML. auto = <map>_rooms.yaml if it exists; none disables.",
    )
    goal_snapshot_args = [
        DeclareLaunchArgument(
            "use_goal_snapshot", default_value="false", choices=["true", "false"],
            description="Upload one photo from the dedicated USB webcam per successful Nav2 goal.",
        ),
        DeclareLaunchArgument(
            "snapshot_upload_url", default_value="",
            description="e.g. http://<PC_LAN_IP>:8000/api/robot/room-captures (token: ~/.dynamuhsim/room_capture.token)",
        ),
    ]
    odom_source_arg = DeclareLaunchArgument(
        "odom_source",
        default_value="lidar",
        choices=["lidar", "wheel_ekf", "adaptive"],
        description="Odometry source. wheel_ekf disables D1 shadow by default (set adaptive_odom_shadow:=true to enable); adaptive opts in to D1 authority.",
    )
    adaptive_odom_shadow_arg = DeclareLaunchArgument(
        "adaptive_odom_shadow",
        default_value="false",
        choices=["true", "false"],
        description="Run D1 adaptive odometry and supervisor in shadow alongside wheel_ekf.",
    )
    use_agent_arg = DeclareLaunchArgument("use_agent", default_value="true")
    use_lidar_arg = DeclareLaunchArgument(
        "use_lidar", default_value="true", description="Start the C1 driver; false uses an existing /scan publisher.",
    )
    use_camera_arg = DeclareLaunchArgument(
        "use_camera",
        default_value=PythonExpression([
            "'true' if '", LaunchConfiguration("social_mode"), "' != 'off' else 'false'",
        ]),
        description="Start the D435i for social forecasting by default. Set false for an existing driver. "
                    "Depth costmap, traversability and visual odometry still require the driver.",
    )
    use_depth_costmap_arg = DeclareLaunchArgument(
        "use_depth_costmap",
        default_value="false",
        description="Enable E08.2 D435i PCL obstacle pipeline + Nav2 VoxelLayer in local_costmap.",
    )
    use_traversability_costmap_arg = DeclareLaunchArgument(
        "use_traversability_costmap",
        default_value="false",
        description="Enable the E08.6E.5 traversability layer and the RGB-D/Voxel pipeline.",
    )
    use_traversability_safety_arg = DeclareLaunchArgument(
        "use_traversability_safety", default_value="false", choices=["true", "false"],
        description="Enable the E08.6E.6 velocity supervisor on the local motor command owner.",
    )
    traversability_strict_arg = DeclareLaunchArgument(
        "traversability_strict", default_value="true", choices=["true", "false"],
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
        description="MPPI Omni (mecanum) or DiffDrive with lateral velocity and acceleration locked to zero.",
    )
    allow_strafe_arg = DeclareLaunchArgument(
        "allow_strafe",
        default_value=PythonExpression([
            "'true' if '", LaunchConfiguration("drive_mode"), "' == 'mecanum' else 'false'",
        ]),
        description="Legacy flag, inferred from drive_mode. Explicit values must agree with drive_mode.",
    )
    owner_arg = DeclareLaunchArgument("external_command_owner", default_value="false", description="True when native Website bridge owns the sole motor output")
    motor_arg = DeclareLaunchArgument("enable_motor_output", default_value="false", description="Operator-only activation; no implicit autonomous lease")
    auto_nav_arg = DeclareLaunchArgument(
        "auto_authorize_nav", default_value="false", choices=["true", "false"],
        description="Explicitly authorize the local Nav2 command lease in a supervised run.",
    )
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true")

    use_wheel_ekf = PythonExpression(["'", LaunchConfiguration("odom_source"), "' in ('wheel_ekf', 'adaptive')"])
    adaptive_mode = PythonExpression([
        "'active' if '", LaunchConfiguration("odom_source"), "' == 'adaptive' else ("
        "'shadow' if '", LaunchConfiguration("adaptive_odom_shadow"), "'.lower() == 'true' else 'off')"
    ])
    use_lidar_odom = PythonExpression(["'", LaunchConfiguration("odom_source"), "' == 'lidar'"])
    enable_visual_odom = PythonExpression([
        "'true' if ('", LaunchConfiguration("odom_source"), "' == 'wheel_ekf' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() == 'true') else 'false'"
    ])

    use_traversability = LaunchConfiguration("use_traversability_costmap")
    use_supervisor = LaunchConfiguration("use_traversability_safety")
    flat_floor_demo = LaunchConfiguration("flat_floor_demo")
    need_ground_grid = PythonExpression([
        "'", use_traversability, "'.lower() == 'true' or '", use_supervisor, "' == 'true'",
    ])
    need_depth = PythonExpression([
        "'", LaunchConfiguration("use_depth_costmap"), "'.lower() == 'true' or ", need_ground_grid,
    ])
    need_camera = PythonExpression([
        "'true' if ('", LaunchConfiguration("use_camera"), "'.lower() == 'true' or ",
        need_depth, ") else 'false'",
    ])

    robot_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "robot.launch.py")),
                launch_arguments={
                    "use_agent": LaunchConfiguration("use_agent"),
                    "use_lidar": LaunchConfiguration("use_lidar"),
                    "use_camera": need_camera,
                    "camera_height_m": LaunchConfiguration("camera_height_m"),
                    "camera_pitch_deg": LaunchConfiguration("camera_pitch_deg"),
                    "enable_camera_pointcloud": "false",
                    "align_camera_depth": _align_camera_depth(enable_visual_odom),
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

    depth_cloud_filter = Node(
        package="dynamuhsim_navigation",
        executable="rgbd_obstacle_cloud_node",
        name="rgbd_obstacle_cloud_node",
        condition=IfCondition(need_depth),
        parameters=[
            os.path.join(nav_share, "config", "rgbd_obstacle_cloud.yaml"),
            {"enable_ground_grid": ParameterValue(need_ground_grid, value_type=bool)},
        ],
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

    cmd_mux = Node(
        package="dynamuhsim_navigation",
        executable="cmd_mux_node.py",
        parameters=[{
            "website_topic": "/cmd_vel_web",
            "teleop_topic": "/cmd_vel",
            "accept_manual_topics": ParameterValue(
                PythonExpression(["'", LaunchConfiguration("external_command_owner"),
                                  "'.lower() != 'true' and '", flat_floor_demo, "' != 'true'"]),
                value_type=bool,
            ),
            "teleop_alt_topic": "/cmd_vel_teleop",
            "nav_topic": PythonExpression([
                "'/cmd_vel_smoothed' if '", use_supervisor,
                "'.lower() == 'true' else '/cmd_vel_nav_checked'",
            ]),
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
            "nav_collision_checked": ParameterValue(
                PythonExpression(["'", use_supervisor, "'.lower() != 'true'"]), value_type=bool,
            ),
            "traversability.strict": ParameterValue(PythonExpression([
                "'", flat_floor_demo, "' != 'true' and '", LaunchConfiguration("traversability_strict"), "'.lower() == 'true'",
            ]), value_type=bool),
            "traversability.require_observed_floor": ParameterValue(flat_floor_demo, value_type=bool),
            "traversability.caution_scale": ParameterValue(PythonExpression([
                "0.65 if '", flat_floor_demo, "' == 'true' else ",
                str(control_owner_defaults.get("traversability.caution_scale", 0.25)),
            ]), value_type=float),
            "traversability.odom_topic": PythonExpression([
                "'/odometry/filtered' if ", use_wheel_ekf, " else '/odom'",
            ]),
        }],
        output="screen",
    )

    nav2_launch = OpaqueFunction(function=_nav2_bringup_setup)

    return LaunchDescription([
        OpaqueFunction(function=_navigation_network),
        display_env,
        xauth_env,
        map_arg,
        params_arg,
        DeclareLaunchArgument(
            "social_mode", default_value="off", choices=["off", "shadow", "mppi"],
            description="Social-STGCNN. Only mppi adds SocialGridCritic.",
        ),
        DeclareLaunchArgument(
            "social_source", default_value="yolo_rgbd", choices=["yolo_rgbd", "fused", "depth"],
            description="YOLO person + aligned depth, E09.4 LiDAR+RGB-D semantic fusion (fused), or raw depth geometry.",
        ),
        DeclareLaunchArgument(
            "social_start_yolo", default_value="true", choices=["true", "false"],
            description="Set false to reuse an external /perception/human_detections publisher.",
        ),
        DeclareLaunchArgument("yolo_engine_path", default_value="~/.dynamuhsim/models/yolo26n_fp16.engine"),
        DeclareLaunchArgument(
            "social_weight", default_value="6.0",
            description="Non-negative MPPI social cost weight. Zero disables its contribution.",
        ),
        DeclareLaunchArgument(
            "social_backend", default_value=EnvironmentVariable("DYNAMUHSIM_SOCIAL_BACKEND", default_value="tensorrt"),
            choices=["tensorrt", "cpu"], description="GPU TensorRT by default; cpu is an explicit reference/test mode.",
        ),
        keepout_arg,
        OpaqueFunction(function=_validate_keepout),
        rooms_file_arg,
        *goal_snapshot_args,
        odom_source_arg,
        adaptive_odom_shadow_arg,
        use_agent_arg,
        use_lidar_arg,
        use_camera_arg,
        DeclareLaunchArgument("camera_height_m", default_value="auto",
                              description="Measured D435i height above the floor in metres, or auto for URDF defaults."),
        DeclareLaunchArgument("camera_pitch_deg", default_value="auto",
                              description="Measured D435i pitch in degrees, positive down, or auto for URDF defaults."),
        use_depth_costmap_arg,
        use_traversability_costmap_arg,
        use_traversability_safety_arg,
        traversability_strict_arg,
        DeclareLaunchArgument("flat_floor_demo", default_value="false", choices=["true", "false"],
                              description="Low-speed Nav2 demo on a verified flat floor with RGB-D collision checks."),
        use_visual_odom_arg,
        drive_mode_arg,
        allow_strafe_arg,
        OpaqueFunction(function=_validate_drive_mode),
        rviz_arg,
        owner_arg,
        motor_arg,
        auto_nav_arg,
        OpaqueFunction(function=_validate_command_owner),
        OpaqueFunction(function=_semantic_rooms_setup),
        OpaqueFunction(function=_goal_snapshot_setup),
        robot_launch,
        depth_cloud_filter,
        icp_odom_node,
        cmd_mux,
        cmd_vel_bridge,
        nav2_launch,
    ])
