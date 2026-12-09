"""Offline SLAM replay launch file (use_sim_time=true, zero hardware/cmd_vel)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    bringup_share = get_package_share_directory("dynamuhsim_bringup")
    default_slam_cfg = os.path.join(nav_share, "config", "slam_toolbox_offline.yaml")
    default_rviz_cfg = os.path.join(nav_share, "rviz", "slam.rviz")
    ekf_wheel_cfg = os.path.join(bringup_share, "config", "ekf.yaml")
    ekf_vo_cfg = os.path.join(bringup_share, "config", "ekf_vo.yaml")
    rtabmap_vo_cfg = os.path.join(bringup_share, "config", "rtabmap_vo.yaml")

    slam_mode_arg = DeclareLaunchArgument(
        "slam_mode",
        default_value="sync",
        description="SLAM Toolbox node mode: 'sync' (offline queue) or 'async'.",
    )
    slam_params_arg = DeclareLaunchArgument(
        "slam_params_file",
        default_value=default_slam_cfg,
        description="Path to slam_toolbox YAML parameter file.",
    )
    scan_topic_arg = DeclareLaunchArgument(
        "scan_topic",
        default_value="/scan",
        description="Input LaserScan topic consumed by slam_toolbox.",
    )
    enable_scan_filter_arg = DeclareLaunchArgument(
        "enable_scan_filter",
        default_value="false",
        description="Run scan_range_filter_node (/scan -> /scan_slam).",
    )
    scan_min_range_arg = DeclareLaunchArgument(
        "scan_min_range_m",
        default_value="0.12",
        description="Minimum range (m) for scan_range_filter_node.",
    )
    scan_max_range_arg = DeclareLaunchArgument(
        "scan_max_range_m",
        default_value="8.0",
        description="Maximum range (m) for scan_range_filter_node (<=0 disables upper clamp).",
    )
    strip_map_odom_arg = DeclareLaunchArgument(
        "strip_map_odom",
        default_value="true",
        description="Strip any recorded map->odom TF from /bag/tf.",
    )
    strip_odom_base_arg = DeclareLaunchArgument(
        "strip_odom_base",
        default_value="false",
        description="Strip recorded odom->base_footprint TF (auto-true when odom_mode != bag).",
    )
    odom_mode_arg = DeclareLaunchArgument(
        "odom_mode",
        default_value="bag",
        choices=["bag", "wheel_ekf", "wheel_vo_ekf", "wheel_vo_ekf_corrected", "d0", "d1", "d2"],
        description="Odometry source. D0–D2 use the adaptive frontend.",
    )
    adaptive_params_arg = DeclareLaunchArgument(
        "adaptive_params_file",
        default_value=os.path.join(nav_share, "config", "adaptive_odometry.yaml"),
        description="Adaptive frontend matcher and buffering parameters.",
    )
    output_dir_arg = DeclareLaunchArgument(
        "output_dir",
        default_value="/tmp/offline_slam_run",
        description="Directory where trajectory.csv and runtime_stats.json are saved.",
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="Launch RViz2 with use_sim_time=true.",
    )

    strip_odom_effective = PythonExpression([
        "'true' if '", LaunchConfiguration("odom_mode"), "' != 'bag' or '",
        LaunchConfiguration("strip_odom_base"), "'.lower() == 'true' else 'false'"
    ])
    use_wheel_ekf_only = PythonExpression([
        "'", LaunchConfiguration("odom_mode"), "' == 'wheel_ekf'"
    ])
    use_wheel_vo_ekf = PythonExpression([
        "'", LaunchConfiguration("odom_mode"), "' in ('wheel_vo_ekf', 'wheel_vo_ekf_corrected')"
    ])
    use_rgbd_odom = PythonExpression([
        "'", LaunchConfiguration("odom_mode"), "' in ('wheel_vo_ekf', 'wheel_vo_ekf_corrected', 'd2')"
    ])
    use_replay_vo = PythonExpression([
        "'", LaunchConfiguration("odom_mode"), "' in ('wheel_vo_ekf_corrected', 'd2')"
    ])
    use_adaptive = PythonExpression([
        "'", LaunchConfiguration("odom_mode"), "' in ('d0', 'd1', 'd2')"
    ])
    adaptive_input_scan = PythonExpression([
        "'/scan_slam' if ", use_adaptive, " and '", LaunchConfiguration("scan_topic"),
        "' == '/scan' else '", LaunchConfiguration("scan_topic"), "'"
    ])
    use_scan_filter = PythonExpression([
        use_adaptive, " or '", LaunchConfiguration("enable_scan_filter"), "'.lower() == 'true'"
    ])
    backend_scan_topic = PythonExpression([
        "'/scan_adaptive' if ", use_adaptive, " else '", LaunchConfiguration("scan_topic"), "'"
    ])

    tf_sanitizer = Node(
        package="dynamuhsim_navigation",
        executable="offline_tf_sanitizer.py",
        name="offline_tf_sanitizer",
        parameters=[{
            "use_sim_time": True,
            "in_topic": "/bag/tf",
            "out_topic": "/tf",
            "strip_map_odom": LaunchConfiguration("strip_map_odom"),
            "strip_odom_base": strip_odom_effective,
        }],
        output="screen",
    )

    ekf_wheel_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_wheel_ekf_only),
        parameters=[ekf_wheel_cfg, {"use_sim_time": True}],
        output="screen",
    )

    adaptive_prior = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_adaptive),
        parameters=[ekf_wheel_cfg, {"use_sim_time": True, "publish_tf": False}],
        remappings=[("odometry/filtered", "/odometry/adaptive_prior")],
        output="screen",
    )

    replay_rgbd_sync = Node(
        package="dynamuhsim_navigation",
        executable="offline_rgbd_sync_node.py",
        condition=IfCondition(use_replay_vo),
        parameters=[{"use_sim_time": True, "output_dir": LaunchConfiguration("output_dir")}],
        output="screen",
    )

    rgbd_odometry_node = Node(
        package="rtabmap_odom",
        executable="rgbd_odometry",
        name="rgbd_odometry",
        condition=IfCondition(use_rgbd_odom),
        parameters=[
            rtabmap_vo_cfg,
            {
                "use_sim_time": True,
                # Do not aggressively drop frames during bursty MCAP bag chunk playback
                "always_process_most_recent_frame": False,
                "subscribe_rgbd": ParameterValue(use_replay_vo, value_type=bool),
            },
        ],
        remappings=[
            ("rgb/image", "/camera/camera/color/image_raw"),
            ("depth/image", "/camera/camera/aligned_depth_to_color/image_raw"),
            ("rgb/camera_info", "/camera/camera/color/camera_info"),
            ("odom", "/visual/odom"),
            ("rgbd_image", "/visual/replay_rgbd"),
        ],
        output="screen",
    )

    vo_quality_gate_node = Node(
        package="dynamuhsim_bringup",
        executable="vo_quality_gate_node.py",
        name="vo_quality_gate_node",
        condition=IfCondition(use_rgbd_odom),
        parameters=[{
            "use_sim_time": True,
            "input_odom_topic": "/visual/odom",
            "output_odom_topic": "/visual/odom_validated",
            "offline_reorder": ParameterValue(use_replay_vo, value_type=bool),
            "offline_output_dir": LaunchConfiguration("output_dir"),
        }],
        output="screen",
    )

    ekf_vo_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_wheel_vo_ekf),
        parameters=[ekf_vo_cfg, {"use_sim_time": True}],
        output="screen",
    )

    scan_filter_node = Node(
        package="dynamuhsim_navigation",
        executable="scan_range_filter_node.py",
        name="scan_range_filter_node",
        condition=IfCondition(use_scan_filter),
        parameters=[{
            "use_sim_time": True,
            "in_topic": "/scan",
            "out_topic": adaptive_input_scan,
            "min_range_m": LaunchConfiguration("scan_min_range_m"),
            "max_range_m": LaunchConfiguration("scan_max_range_m"),
            "use_nan": True,
        }],
        output="screen",
    )

    adaptive_frontend = Node(
        package="dynamuhsim_navigation",
        executable="adaptive_odometry_node.py",
        name="adaptive_odometry",
        condition=IfCondition(use_adaptive),
        parameters=[LaunchConfiguration("adaptive_params_file"), {
            "use_sim_time": True,
            "scan_topic": adaptive_input_scan,
            "scan_min_range_m": ParameterValue(LaunchConfiguration("scan_min_range_m"), value_type=float),
            "scan_max_range_m": ParameterValue(LaunchConfiguration("scan_max_range_m"), value_type=float),
            "mode": LaunchConfiguration("odom_mode"),
            "publish_tf": True,
            "publish_slam_scan": True,
            "output_dir": LaunchConfiguration("output_dir"),
        }],
        additional_env={"OPENBLAS_NUM_THREADS": "1"},
        output="screen",
    )

    is_sync = PythonExpression(["'", LaunchConfiguration("slam_mode"), "' == 'sync'"])
    is_async = PythonExpression(["'", LaunchConfiguration("slam_mode"), "' == 'async'"])

    def _make_slam_node(executable: str, cond):
        return LifecycleNode(
            package="slam_toolbox",
            executable=executable,
            name="slam_toolbox",
            namespace="",
            condition=cond,
            parameters=[
                LaunchConfiguration("slam_params_file"),
                {
                    "use_sim_time": True,
                    "scan_topic": backend_scan_topic,
                },
            ],
            output="screen",
        )

    sync_slam_node = _make_slam_node("sync_slam_toolbox_node", IfCondition(is_sync))
    async_slam_node = _make_slam_node("async_slam_toolbox_node", IfCondition(is_async))

    def _lifecycle_events(node_action, cond):
        configure = EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=matches_action(node_action),
                transition_id=Transition.TRANSITION_CONFIGURE,
            ),
            condition=cond,
        )
        activate = RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=node_action,
                start_state="configuring",
                goal_state="inactive",
                entities=[
                    LogInfo(msg="[OfflineSLAM] Activating slam_toolbox lifecycle node."),
                    EmitEvent(
                        event=ChangeState(
                            lifecycle_node_matcher=matches_action(node_action),
                            transition_id=Transition.TRANSITION_ACTIVATE,
                        )
                    ),
                ],
            ),
            condition=cond,
        )
        return [configure, activate]

    run_recorder = Node(
        package="dynamuhsim_navigation",
        executable="offline_run_recorder.py",
        name="offline_run_recorder",
        parameters=[{
            "use_sim_time": True,
            "output_dir": LaunchConfiguration("output_dir"),
            "scan_topic": backend_scan_topic,
            "allow_latest_odom_fallback": ParameterValue(PythonExpression(["not ", use_adaptive]), value_type=bool),
        }],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", default_rviz_cfg],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription([
        slam_mode_arg,
        slam_params_arg,
        scan_topic_arg,
        enable_scan_filter_arg,
        scan_min_range_arg,
        scan_max_range_arg,
        strip_map_odom_arg,
        strip_odom_base_arg,
        odom_mode_arg,
        adaptive_params_arg,
        output_dir_arg,
        rviz_arg,
        tf_sanitizer,
        ekf_wheel_node,
        adaptive_prior,
        replay_rgbd_sync,
        rgbd_odometry_node,
        vo_quality_gate_node,
        ekf_vo_node,
        scan_filter_node,
        adaptive_frontend,
        sync_slam_node,
        *_lifecycle_events(sync_slam_node, IfCondition(is_sync)),
        async_slam_node,
        *_lifecycle_events(async_slam_node, IfCondition(is_async)),
        run_recorder,
        rviz_node,
    ])
