#!/usr/bin/python3
"""Wheel-odometry-only launch: URDF/TF + micro-ROS agent + mecanum_odom_node (sole odom TF owner)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory("dynamuhsim_description")
    dims_file = os.path.join(desc_share, "config", "dimensions.yaml")

    use_agent_arg = DeclareLaunchArgument("use_agent", default_value="true")
    agent_port_arg = DeclareLaunchArgument("agent_port", default_value="/dev/dynamuhsim_base")
    agent_baud_arg = DeclareLaunchArgument("agent_baud", default_value="115200")
    publish_tf_arg = DeclareLaunchArgument("publish_tf", default_value="true")

    urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "display.launch.py")),
        launch_arguments={
            "use_joint_state_publisher": "false",
            "joint_states_topic": "/dynamuhsim/joint_states",
            "rviz": "false",
        }.items(),
    )

    agent_node = Node(
        package="micro_ros_agent",
        executable="micro_ros_agent",
        name="micro_ros_agent",
        condition=IfCondition(LaunchConfiguration("use_agent")),
        arguments=[
            "serial",
            "--dev",
            LaunchConfiguration("agent_port"),
            "-b",
            LaunchConfiguration("agent_baud"),
            "-v4",
        ],
        output="screen",
    )

    mecanum_odom_node = Node(
        package="dynamuhsim_bringup",
        executable="mecanum_odom_node.py",
        name="mecanum_odom_node",
        parameters=[{
            "dimensions_file": dims_file,
            "publish_tf": LaunchConfiguration("publish_tf"),
            "odom_frame": "odom",
            "base_frame": "base_footprint",
            "joint_states_topic": "/dynamuhsim/joint_states",
            "odom_topic": "/wheel/odom",
        }],
        output="screen",
    )

    return LaunchDescription([
        use_agent_arg,
        agent_port_arg,
        agent_baud_arg,
        publish_tf_arg,
        urdf_launch,
        agent_node,
        mecanum_odom_node,
    ])
