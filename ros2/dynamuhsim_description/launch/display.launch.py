#!/usr/bin/python3
"""Launch robot_state_publisher (and optional joint_state_publisher/RViz2) for DynamuhSim URDF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory("dynamuhsim_description")
    default_model = os.path.join(desc_share, "urdf", "dynamuhsim.urdf.xacro")
    default_dims = os.path.join(desc_share, "config", "dimensions.yaml")

    model_arg = DeclareLaunchArgument("model", default_value=default_model)
    dims_arg = DeclareLaunchArgument("dimensions_file", default_value=default_dims)
    camera_height_arg = DeclareLaunchArgument("camera_height_m", default_value="auto")
    camera_pitch_arg = DeclareLaunchArgument("camera_pitch_deg", default_value="auto")
    use_jsp_arg = DeclareLaunchArgument("use_joint_state_publisher", default_value="true")
    js_topic_arg = DeclareLaunchArgument("joint_states_topic", default_value="/joint_states")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="false")

    robot_description = ParameterValue(
        Command([
            "xacro ",
            LaunchConfiguration("model"),
            " dimensions_file:=",
            LaunchConfiguration("dimensions_file"),
            " camera_height_m:=", LaunchConfiguration("camera_height_m"),
            " camera_pitch_deg:=", LaunchConfiguration("camera_pitch_deg"),
        ]),
        value_type=str,
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        remappings=[("joint_states", LaunchConfiguration("joint_states_topic"))],
        output="screen",
    )

    jsp_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        condition=IfCondition(LaunchConfiguration("use_joint_state_publisher")),
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        model_arg, dims_arg, camera_height_arg, camera_pitch_arg,
        use_jsp_arg, js_topic_arg, rviz_arg, rsp_node, jsp_node, rviz_node
    ])
