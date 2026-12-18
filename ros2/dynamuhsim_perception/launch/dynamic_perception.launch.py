#!/usr/bin/python3
"""Launch E09.1/E09.2 dynamic object perception independently of Nav2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("dynamuhsim_perception")
    default_params = os.path.join(pkg_share, "config", "dynamic_perception.yaml")
    default_rviz = os.path.join(pkg_share, "rviz", "perception.rviz")

    disp = os.environ.get("DISPLAY", "")
    if not disp or (
        disp.startswith(":")
        and not os.path.exists(f"/tmp/.X11-unix/X{disp[1:].split('.')[0]}")
    ):
        for candidate in ("1", "0"):
            if os.path.exists(f"/tmp/.X11-unix/X{candidate}"):
                disp = f":{candidate}"
                break
        else:
            disp = ":1"
    xauth = os.environ.get("XAUTHORITY", "")
    default_xauth = f"/run/user/{os.getuid()}/gdm/Xauthority"
    if not xauth or not os.path.exists(xauth):
        xauth = default_xauth

    display_env = SetEnvironmentVariable(name="DISPLAY", value=disp)
    xauth_env = SetEnvironmentVariable(name="XAUTHORITY", value=xauth)

    params_arg = DeclareLaunchArgument("params_file", default_value=default_params)
    scan_arg = DeclareLaunchArgument("scan_topic", default_value="/scan")
    odom_frame_arg = DeclareLaunchArgument("odom_frame", default_value="odom")
    base_frame_arg = DeclareLaunchArgument("base_frame", default_value="base_footprint")
    sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")
    use_human_arg = DeclareLaunchArgument("use_human_detector", default_value="true")
    use_fusion_arg = DeclareLaunchArgument("use_fusion", default_value="true")
    engine_arg = DeclareLaunchArgument(
        "yolo_engine_path",
        default_value=os.path.expanduser("~/.dynamuhsim/models/yolo26n_fp16.engine"),
    )
    rviz_arg = DeclareLaunchArgument("rviz", default_value="false")

    perception_node = Node(
        package="dynamuhsim_perception",
        executable="dynamic_perception_node",
        name="dynamic_perception_node",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "scan_topic": LaunchConfiguration("scan_topic"),
                "odom_frame": LaunchConfiguration("odom_frame"),
                "base_frame": LaunchConfiguration("base_frame"),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            },
        ],
    )

    human_detector_node = Node(
        package="dynamuhsim_perception",
        executable="human_detector_node",
        name="human_detector_node",
        condition=IfCondition(LaunchConfiguration("use_human_detector")),
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "odom_frame": LaunchConfiguration("odom_frame"),
                "engine_path": LaunchConfiguration("yolo_engine_path"),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            },
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="perception_rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", default_rviz],
        parameters=[
            {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
        ],
        output="screen",
    )

    sensor_fusion_node = Node(
        package="dynamuhsim_perception",
        executable="sensor_fusion_node",
        name="sensor_fusion_node",
        condition=IfCondition(LaunchConfiguration("use_fusion")),
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "odom_frame": LaunchConfiguration("odom_frame"),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        display_env,
        xauth_env,
        params_arg,
        scan_arg,
        odom_frame_arg,
        base_frame_arg,
        sim_time_arg,
        use_human_arg,
        use_fusion_arg,
        engine_arg,
        rviz_arg,
        perception_node,
        human_detector_node,
        sensor_fusion_node,
        rviz_node,
    ])
