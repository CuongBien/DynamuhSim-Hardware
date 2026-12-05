import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory("dynamuhsim_bringup")
    default_vo_params = os.path.join(pkg_bringup, "config", "rtabmap_vo.yaml")
    camera_launch_path = os.path.join(pkg_bringup, "launch", "camera_d435i.launch.py")

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch_path),
        condition=IfCondition(LaunchConfiguration("use_camera")),
        launch_arguments={
            "use_urdf": LaunchConfiguration("use_urdf"),
            "enable_pointcloud": LaunchConfiguration("enable_pointcloud"),
            "rviz": "false",
        }.items(),
    )

    rgbd_odometry_node = Node(
        package="rtabmap_odom",
        executable="rgbd_odometry",
        name="rgbd_odometry",
        output="screen",
        emulate_tty=True,
        parameters=[LaunchConfiguration("params_file")],
        remappings=[
            ("rgb/image", "/camera/camera/color/image_raw"),
            ("depth/image", "/camera/camera/aligned_depth_to_color/image_raw"),
            ("rgb/camera_info", "/camera/camera/color/camera_info"),
            ("odom", LaunchConfiguration("odom_topic")),
        ],
    )

    vo_quality_gate_node = Node(
        package="dynamuhsim_bringup",
        executable="vo_quality_gate_node.py",
        name="vo_quality_gate_node",
        condition=IfCondition(LaunchConfiguration("use_quality_gate")),
        output="screen",
        parameters=[{
            "input_odom_topic": LaunchConfiguration("odom_topic"),
            "output_odom_topic": LaunchConfiguration("validated_odom_topic"),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_camera",
            default_value="true",
            description="Launch D435i RGB-D camera alongside rgbd_odometry",
        ),
        DeclareLaunchArgument(
            "enable_pointcloud",
            default_value="false",
            description="Enable D435i PointCloud2 output when launching camera_d435i.",
        ),
        DeclareLaunchArgument(
            "use_urdf",
            default_value="true",
            description="Publish robot URDF TF frames when launching camera_d435i",
        ),
        DeclareLaunchArgument(
            "use_quality_gate",
            default_value="true",
            description="Run E07.3A VO Quality Gate node",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_vo_params,
            description="Path to RTAB-Map rgbd_odometry YAML configuration",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/visual/odom",
            description="Output Odometry topic for RGB-D visual odometry",
        ),
        DeclareLaunchArgument(
            "validated_odom_topic",
            default_value="/visual/odom_validated",
            description="Filtered Odometry output topic from VO Quality Gate",
        ),
        camera_launch,
        rgbd_odometry_node,
        vo_quality_gate_node,
    ])
