"""Social forecasting arguments and nodes shared by every launch that drives the robot."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression

from .social import DEFAULT_WEIGHT


def social_arguments():
    return [
        DeclareLaunchArgument(
            "social_mode", default_value="mppi", choices=["off", "shadow", "mppi"],
            description="Social-STGCNN. mppi (default) lets forecasts steer the robot, shadow only shows them.",
        ),
        DeclareLaunchArgument(
            "social_profile", default_value="dual", choices=["dual", "full52", "eth"],
            description="dual (default): Full52 for 1.2 s, then the authors' ETH checkpoint to 4.8 s, with "
                        "calibrated uncertainty. full52 or eth run one checkpoint alone.",
        ),
        DeclareLaunchArgument(
            "social_planning",
            default_value=PythonExpression([
                "'predictive' if '", LaunchConfiguration("social_mode"), "' == 'mppi' and '",
                LaunchConfiguration("social_profile"), "' != 'eth' else 'grid'",
            ]),
            choices=["grid", "predictive"],
            description="predictive yields, stops or passes people early. It requires MPPI and dual or full52.",
        ),
        DeclareLaunchArgument(
            "social_source", default_value="fused", choices=["yolo_rgbd", "fused", "depth"],
            description="LiDAR + YOLO RGB-D fusion, YOLO person + aligned depth, or raw depth geometry.",
        ),
        DeclareLaunchArgument(
            "social_start_yolo", default_value="true", choices=["true", "false"],
            description="Set false to reuse an external /perception/human_detections publisher.",
        ),
        DeclareLaunchArgument("yolo_engine_path", default_value="~/.dynamuhsim/models/yolo26n_fp16.engine"),
        DeclareLaunchArgument(
            "social_weight", default_value=str(DEFAULT_WEIGHT),
            description="Non-negative MPPI cost weight of the AI forecast. Zero disables its contribution.",
        ),
        DeclareLaunchArgument(
            "social_backend", default_value=EnvironmentVariable("DYNAMUHSIM_SOCIAL_BACKEND", default_value="tensorrt"),
            choices=["tensorrt", "cpu"], description="GPU TensorRT by default; cpu is an explicit reference/test mode.",
        ),
    ]


def social_settings(context):
    """Return mode, planning, profile and weight after rejecting unsupported combinations."""
    def value(name, default):
        return LaunchConfiguration(name, default=default).perform(context)

    mode, planning = value("social_mode", "off"), value("social_planning", "grid")
    profile = value("social_profile", "dual")
    if planning == "predictive" and (mode != "mppi" or profile == "eth"):
        raise ValueError("predictive requires social_mode:=mppi and social_profile:=dual or full52")
    return mode, planning, profile, value("social_weight", str(DEFAULT_WEIGHT))


def forecaster_actions(context):
    """Start one detector and forecaster unless social forecasting is off."""
    mode, planning, profile, _ = social_settings(context)
    if mode == "off":
        return []
    share = Path(get_package_share_directory("mecanum_social_grid"))
    return [GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/social_depth.launch.py")),
        launch_arguments={
            "social_mode": mode,
            "social_profile": profile,
            "social_planning": planning,
            "social_source": LaunchConfiguration("social_source"),
            "social_start_yolo": LaunchConfiguration("social_start_yolo"),
            "yolo_engine_path": LaunchConfiguration("yolo_engine_path"),
            "social_backend": LaunchConfiguration("social_backend", default="tensorrt"),
            "use_sim_time": "false",
            "rviz": "false",
        }.items(),
    )])]


def camera_argument(unless="false"):
    """Camera switch for launches that run beside localization.launch.py."""
    return DeclareLaunchArgument(
        "use_camera", choices=["true", "false"],
        default_value=PythonExpression([
            "'true' if '", LaunchConfiguration("social_mode"), "' != 'off' and '", unless, "' != 'true' else 'false'",
        ]),
        description="Start the D435i for people detection. Set false when another launch already runs it.",
    )


def camera_actions(context):
    if LaunchConfiguration("use_camera").perform(context) != "true":
        return []
    share = Path(get_package_share_directory("dynamuhsim_bringup"))
    return [GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/camera_d435i.launch.py")),
        launch_arguments={"use_urdf": "false", "enable_pointcloud": "false",
                          "align_depth": "true", "rviz": "false"}.items(),
    )])]
