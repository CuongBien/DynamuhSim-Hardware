#!/usr/bin/python3
"""ROS 2 Jazzy launch file for YDLIDAR X3 on DynamuhSim."""

import math
import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _euler_to_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _load_lidar_static_tf() -> tuple[float, float, float, float, float, float, float]:
    try:
        desc_share = get_package_share_directory("dynamuhsim_description")
        dims_path = os.path.join(desc_share, "config", "dimensions.yaml")
        with open(dims_path, "r", encoding="utf-8") as handle:
            dims = yaml.safe_load(handle) or {}
        lidar = dims["lidar"]
        wheel_r = float(dims["wheels"]["radius"])
        x = float(lidar["x"])
        y = float(lidar["y"])
        z = float(lidar["z_from_floor"]) - wheel_r
        qx, qy, qz, qw = _euler_to_quaternion(
            float(lidar["roll"]), float(lidar["pitch"]), float(lidar["yaw"])
        )
        return x, y, z, qx, qy, qz, qw
    except (PackageNotFoundError, FileNotFoundError, KeyError, TypeError, ValueError):
        return 0.060, 0.0, 0.209, 0.0, 0.0, 1.0, 0.0


def _launch_setup(context, *args, **kwargs):
    share_dir = get_package_share_directory("dynamuhsim_lidar")
    params_file = os.path.expanduser(LaunchConfiguration("params_file").perform(context))
    if not os.path.isfile(params_file):
        raise RuntimeError(
            f"YDLIDAR X3 parameter file not found: {params_file}. "
            "Omit params_file to use the installed X3 preset."
        )
    port = LaunchConfiguration("port").perform(context).strip()
    fixed_resolution = LaunchConfiguration("fixed_resolution").perform(context)
    use_static_tf = LaunchConfiguration("use_static_tf")
    rviz = LaunchConfiguration("rviz")
    rviz_config = os.path.join(share_dir, "rviz", "ydlidar_x3.rviz")

    parameters = [params_file]
    if port:
        parameters.append({"port": port})
    if fixed_resolution:
        parameters.append({"fixed_resolution": fixed_resolution == "true"})

    driver_node = Node(
        package="ydlidar_ros2_driver",
        executable="ydlidar_ros2_driver_node",
        name="ydlidar_ros2_driver_node",
        namespace="/",
        output="screen",
        emulate_tty=True,
        parameters=parameters,
    )

    x, y, z, qx, qy, qz, qw = _load_lidar_static_tf()
    tf2_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_pub_laser",
        condition=IfCondition(use_static_tf),
        arguments=[
            "--x", f"{x:.6f}",
            "--y", f"{y:.6f}",
            "--z", f"{z:.6f}",
            "--qx", f"{qx:.6f}",
            "--qy", f"{qy:.6f}",
            "--qz", f"{qz:.6f}",
            "--qw", f"{qw:.6f}",
            "--frame-id", "base_link",
            "--child-frame-id", "laser_frame",
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(rviz),
        arguments=["-d", rviz_config],
        output="screen",
    )

    return [driver_node, tf2_node, rviz_node]


def generate_launch_description():
    share_dir = get_package_share_directory("dynamuhsim_lidar")
    default_params = os.path.join(share_dir, "config", "x3.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Path to the YDLIDAR X3 ROS 2 parameters file.",
        ),
        DeclareLaunchArgument(
            "port",
            default_value="",
            description="Optional serial port override (e.g. /dev/ydlidar or /dev/ttyUSB0).",
        ),
        DeclareLaunchArgument(
            "fixed_resolution",
            default_value="",
            choices=["", "true", "false"],
            description="Optional scan resolution override. Leave empty to use the parameters file.",
        ),
        DeclareLaunchArgument(
            "use_static_tf",
            default_value="true",
            description="Publish static transform base_link -> laser_frame (set false when robot_state_publisher runs).",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz2 with Best-Effort /scan preset.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
