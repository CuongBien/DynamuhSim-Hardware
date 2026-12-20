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
    if (LaunchConfiguration("social_source").perform(context) != "yolo_rgbd"
            or LaunchConfiguration("social_start_yolo").perform(context) != "true"):
        return []
    engine = Path(LaunchConfiguration("yolo_engine_path").perform(context)).expanduser()
    if not engine.is_file():
        raise FileNotFoundError(f"Missing YOLO TensorRT engine {engine}. Set yolo_engine_path:=... or build it first.")
    share = Path(get_package_share_directory("dynamuhsim_perception"))
    # Launch only the human detector. The E09 LiDAR tracker and second RViz
    # from dynamic_perception.launch.py are not inputs to this pipeline.
    return [Node(
        package="dynamuhsim_perception", executable="human_detector_node",
        name="human_detector_node", output="screen",
        parameters=[
            str(share / "config/dynamic_perception.yaml"),
            {
                "engine_path": str(engine),
                "auto_enable_align_depth": False,
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
            },
        ],
    )]


def generate_launch_description():
    grid = PythonExpression([
        "'/social/grid' if '", LaunchConfiguration("social_mode"),
        "' == 'mppi' else '/shadow/grid'",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("social_mode", default_value="shadow", choices=["shadow", "mppi"]),
        DeclareLaunchArgument("social_source", default_value="yolo_rgbd", choices=["yolo_rgbd", "depth"]),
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
            package="mecanum_social_grid", executable="social_stgcnn", output="screen",
            additional_env={"DYNAMUHSIM_SOCIAL_BACKEND": LaunchConfiguration("social_backend")},
            parameters=[{
                "social_mode": LaunchConfiguration("social_mode"),
                "social_source": LaunchConfiguration("social_source"),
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
