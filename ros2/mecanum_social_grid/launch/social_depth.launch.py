"""Start one RGB-D detector and forecaster, or use the legacy geometry source."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def detector(context):
    source = LaunchConfiguration("social_source").perform(context)
    if source not in ("yolo_rgbd", "fused"):
        return []
    share = Path(get_package_share_directory("dynamuhsim_perception"))
    params_file = str(share / "config/dynamic_perception.yaml")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    nodes = []
    if LaunchConfiguration("social_start_yolo").perform(context) == "true":
        engine = Path(LaunchConfiguration("yolo_engine_path").perform(context)).expanduser()
        if not engine.is_file():
            raise FileNotFoundError(
                f"Missing YOLO TensorRT engine {engine}. Set yolo_engine_path:=..., "
                "build it first, or drive without AI using social_mode:=off."
            )
        nodes.append(Node(
            package="dynamuhsim_perception", executable="human_detector_node",
            name="human_detector_node", output="screen", respawn=True, respawn_delay=2.0,
            parameters=[
                params_file,
                {
                    "engine_path": str(engine),
                    "auto_enable_align_depth": False,
                    "use_sim_time": use_sim_time,
                },
            ],
        ))
    if source == "fused":
        # E09.1/E09.4: 360-deg LiDAR static/dynamic tracker + semantic/geometric EKF fusion.
        nodes.append(Node(
            package="dynamuhsim_perception", executable="dynamic_perception_node",
            name="dynamic_perception_node", output="screen", respawn=True, respawn_delay=2.0,
            parameters=[
                params_file,
                {
                    "scan_topic": "/scan",
                    "odom_frame": "odom",
                    "base_frame": "base_footprint",
                    "use_sim_time": use_sim_time,
                },
            ],
        ))
        nodes.append(Node(
            package="dynamuhsim_perception", executable="sensor_fusion_node",
            name="sensor_fusion_node", output="screen", respawn=True, respawn_delay=2.0,
            parameters=[
                params_file,
                {
                    "odom_frame": "odom",
                    "use_sim_time": use_sim_time,
                },
            ],
        ))
    return nodes


def generate_launch_description():
    grid = PythonExpression([
        "'/social/grid' if '", LaunchConfiguration("social_mode"),
        "' == 'mppi' else '/shadow/grid'",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("social_mode", default_value="shadow", choices=["shadow", "mppi"]),
        DeclareLaunchArgument("social_planning", default_value="grid", choices=["grid", "predictive"]),
        DeclareLaunchArgument("social_profile", default_value="dual", choices=["dual", "near_far", "jmid", "jmid_risk", "full52", "eth", "cv8", "tutr", "imm",
                                       "full52_robust", "tutr_robust"]),
        DeclareLaunchArgument("social_source", default_value="yolo_rgbd", choices=["yolo_rgbd", "fused", "depth"]),
        # Ablation of a 100 ms model: false,* is E0 (1678a65), true,false is E1, true,true is E2. Of dual: false,* is V4
        # (9a2e09c), true,true is V4+. Only the fused source uses them, but false also gives dual V4's fixed RGB-D noise.
        DeclareLaunchArgument("social_fused_ids", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("social_warm_start", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("social_lidar_movers", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("social_memory", default_value="0.0"),
        DeclareLaunchArgument("social_warm_start_std", default_value="0.35"),
        DeclareLaunchArgument("social_imm_config", default_value=""),
        DeclareLaunchArgument("social_start_yolo", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("yolo_engine_path", default_value="~/.dynamuhsim/models/yolo26n_fp16.engine"),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "social_backend", choices=["tensorrt", "cpu"],
            default_value=EnvironmentVariable("DYNAMUHSIM_SOCIAL_BACKEND", default_value="tensorrt"),
        ),
        OpaqueFunction(function=detector),
        Node(
            package="mecanum_social_grid", executable="social_stgcnn", output="screen", respawn=True, respawn_delay=2.0,
            additional_env={"DYNAMUHSIM_SOCIAL_BACKEND": LaunchConfiguration("social_backend")},
            parameters=[{
                "social_mode": LaunchConfiguration("social_mode"),
                "social_planning": LaunchConfiguration("social_planning"),
                "social_profile": LaunchConfiguration("social_profile"),
                "social_source": LaunchConfiguration("social_source"),
                "social_fused_ids": ParameterValue(LaunchConfiguration("social_fused_ids"), value_type=bool),
                "social_warm_start": ParameterValue(LaunchConfiguration("social_warm_start"), value_type=bool),
                "social_lidar_movers": ParameterValue(LaunchConfiguration("social_lidar_movers"), value_type=bool),
                "social_warm_start_std": ParameterValue(LaunchConfiguration("social_warm_start_std"), value_type=float),
                "social_memory": ParameterValue(LaunchConfiguration("social_memory"), value_type=float),
                "social_imm_config": ParameterValue(LaunchConfiguration("social_imm_config"), value_type=str),
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
            }],
            remappings=[("social/grid", grid)],
        ),
        Node(
            package="rviz2", executable="rviz2", name="social_rviz",
            condition=IfCondition(LaunchConfiguration("rviz")),
            arguments=["-d", str(Path(get_package_share_directory("mecanum_social_grid")) / "rviz/social_depth.rviz")],
            parameters=[{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
            output="screen",
        ),
    ])
