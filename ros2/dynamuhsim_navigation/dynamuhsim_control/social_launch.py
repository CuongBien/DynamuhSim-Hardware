"""Social forecasting arguments and nodes shared by every launch that drives the robot."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression

from .social import DEFAULT_WEIGHT, HORIZONS

# Which profiles forecast every 100 ms, as the V3 and V4 planners need. check_launch.py compares this with
# stgcnn_core.PROFILES.
PROFILES = {"dual": True, "near_far": True, "jmid": True, "jmid_risk": True, "full52": True, "eth": False, "cv8": True, "tutr": True, "imm": True,
            "full52_robust": True, "tutr_robust": True}


def default_profile():
    """The method of this checkout, the same one as in social_env.sh."""
    return (Path(get_package_share_directory("dynamuhsim_navigation")) / "config/social_profile.txt").read_text().strip()


def social_arguments():
    return [
        DeclareLaunchArgument(
            "social_mode", default_value="mppi", choices=["off", "shadow", "mppi"],
            description="Pedestrian forecast. mppi (default) lets forecasts steer the robot, shadow only shows them.",
        ),
        DeclareLaunchArgument(
            "social_profile", default_value=default_profile(), choices=list(PROFILES),
            description="Default: config/social_profile.txt. dual: Full52 for 1.2 s, then the authors' ETH checkpoint to 4.8 s, with "
                        "calibrated uncertainty. near_far: Full52 for what to do now and a far network trained on "
                        "THÖR-MAGNI for planning ahead. jmid: one diffusion network that draws 20 "
                        "futures of the whole group, and MPPI judges each one whole. jmid_risk: the same network, "
                        "MPPI also weighs how bad each future is, and the robot finds a safe way out when stuck. full52 or eth run one checkpoint alone. cv8 constant velocity, "
                        "tutr and imm (Kalman CV+CT) forecast 1.2 s. full52_robust and tutr_robust are the same "
                        "networks trained further on noisy tracks.",
        ),
        DeclareLaunchArgument(
            "social_planning",
            default_value=PythonExpression([
                "'predictive' if '", LaunchConfiguration("social_mode"), "' == 'mppi' and '",
                LaunchConfiguration("social_profile"), f"' in {[k for k, v in PROFILES.items() if v]} else 'grid'",
            ]),
            choices=["grid", "predictive"],
            description="predictive yields, stops or passes people early. It requires MPPI. dual, near_far, jmid and jmid_risk use the V4 planner, "
                        "all others the V3 one. eth has no 100 ms forecast and needs grid.",
        ),
        DeclareLaunchArgument(
            "social_source", default_value="fused", choices=["yolo_rgbd", "fused", "depth"],
            description="LiDAR + YOLO RGB-D fusion, YOLO person + aligned depth, or raw depth geometry.",
        ),
        DeclareLaunchArgument(
            "social_fused_ids", default_value="true", choices=["true", "false"],
            description="Fused source: keep the fusion's IDs and real measurement times. false is ablation E0 (1678a65), "
                        "and with dual the original V4 (9a2e09c) for every source.",
        ),
        DeclareLaunchArgument(
            "social_warm_start", default_value="true", choices=["true", "false"],
            description="Fused source: forecast new people by velocity until they have 0.7 s of history (ablation E2, V4+).",
        ),
        DeclareLaunchArgument(
            "social_lidar_movers", choices=["true", "false"],
            default_value=PythonExpression([
                "'true' if '", LaunchConfiguration("social_profile"), "' in ('near_far', 'jmid', 'jmid_risk') and '",
                LaunchConfiguration("social_source"), "' == 'fused' else 'false'",
            ]),
            description="Fused source: walkers outside the camera view whom only the LiDAR sees also count as people. "
                        "On by default with near_far, jmid and jmid_risk.",
        ),
        DeclareLaunchArgument(
            "social_memory",
            default_value=PythonExpression([
                "'2.5' if '", LaunchConfiguration("social_profile"), "' in ('near_far', 'jmid', 'jmid_risk') else '0.0'",
            ]),
            description="Seconds for which walking people who go out of sight are still expected where their last forecast says, unless the "
                        "LiDAR sees that they are not there. 0 forgets them 0.5 s after the last measurement. "
                        "2.5 with near_far, jmid and jmid_risk, at most 4.",
        ),
        DeclareLaunchArgument(
            "social_warm_start_std", default_value="0.35",
            description="Largest velocity deviation in m/s accepted for that forecast.",
        ),
        DeclareLaunchArgument(
            "social_imm_config", default_value="",
            description="social_profile:=imm: parameter file to use instead of the installed config/imm.yaml.",
        ),
        DeclareLaunchArgument(
            "social_model_veto", default_value="true", choices=["true", "false"],
            description="V3 planner: a model that shows someone turning away limits their straight line beyond "
                        "1.2 s (ablation E3). false keeps the straight line for 3.5 s in every case. No effect on dual.",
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
    if planning == "predictive" and (mode != "mppi" or not PROFILES.get(profile)):
        allowed = " or ".join(name for name, ok in PROFILES.items() if ok)
        raise ValueError(f"predictive requires social_mode:=mppi and social_profile:={allowed}")
    return mode, planning, profile, value("social_weight", str(DEFAULT_WEIGHT))


def horizons(context):
    """Settings of the planner that belong to the profile."""
    return HORIZONS.get(LaunchConfiguration("social_profile", default="dual").perform(context))


def model_veto(context):
    """Ablation E3 switch of the V3 planner."""
    return LaunchConfiguration("social_model_veto", default="true").perform(context) == "true"


def forecaster_actions(context):
    """Start one detector and forecaster unless social forecasting is off."""
    mode, planning, profile, _ = social_settings(context)
    if mode == "off":
        return []
    source = LaunchConfiguration("social_source", default="fused").perform(context)
    fused_ids = LaunchConfiguration("social_fused_ids", default="true").perform(context)
    if profile == "imm" and source == "fused" and fused_ids != "true":
        raise ValueError("social_profile:=imm needs social_fused_ids:=true: E0 reports extrapolated positions as measurements")
    share = Path(get_package_share_directory("mecanum_social_grid"))
    return [GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/social_depth.launch.py")),
        launch_arguments={
            "social_mode": mode,
            "social_profile": profile,
            "social_planning": planning,
            "social_source": LaunchConfiguration("social_source"),
            "social_fused_ids": LaunchConfiguration("social_fused_ids", default="true"),
            "social_warm_start": LaunchConfiguration("social_warm_start", default="true"),
            "social_warm_start_std": LaunchConfiguration("social_warm_start_std", default="0.35"),
            "social_lidar_movers": LaunchConfiguration("social_lidar_movers", default="false"),
            "social_memory": LaunchConfiguration("social_memory", default="0.0"),
            "social_imm_config": LaunchConfiguration("social_imm_config", default=""),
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
