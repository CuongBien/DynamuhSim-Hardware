#!/usr/bin/python3
"""Full DynamuhSim ROS 2 Jazzy bringup: URDF/TF, YDLIDAR X3, D435i, micro-ROS, Odom & EKF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("dynamuhsim_bringup")
    desc_share = get_package_share_directory("dynamuhsim_description")
    lidar_share = get_package_share_directory("dynamuhsim_lidar")

    dims_file = os.path.join(desc_share, "config", "dimensions.yaml")
    ekf_file = os.path.join(bringup_share, "config", "ekf.yaml")
    ekf_vo_file = os.path.join(bringup_share, "config", "ekf_vo.yaml")
    rviz_file = os.path.join(bringup_share, "rviz", "sensors_view.rviz")

    use_lidar_arg = DeclareLaunchArgument("use_lidar", default_value="true")
    lidar_model_arg = DeclareLaunchArgument(
        "lidar_model",
        default_value="rplidar_c1",
        choices=["rplidar_c1", "ydlidar_x3"],
        description="Mounted LiDAR driver preset ('rplidar_c1' or 'ydlidar_x3').",
    )
    use_camera_arg = DeclareLaunchArgument("use_camera", default_value="false")
    enable_camera_pointcloud_arg = DeclareLaunchArgument(
        "enable_camera_pointcloud",
        default_value="false",
        description="Enable RealSense D435i PointCloud2 stream (legacy fallback mode).",
    )
    align_camera_depth_arg = DeclareLaunchArgument(
        "align_camera_depth",
        default_value="true",
        description="Enable D435i depth-to-color CPU alignment (needed for VO/RTAB-Map, off for raw Z16 obstacle mode).",
    )
    use_visual_odom_arg = DeclareLaunchArgument(
        "use_visual_odom",
        default_value="false",
        description="Enable D435i RGB-D visual odometry + quality gate fusion into EKF (vx, vy only).",
    )
    use_agent_arg = DeclareLaunchArgument("use_agent", default_value="false")
    use_ekf_arg = DeclareLaunchArgument("use_ekf", default_value="true")
    use_odom_arg = DeclareLaunchArgument("use_odom", default_value="true")
    agent_port_arg = DeclareLaunchArgument("agent_port", default_value="/dev/dynamuhsim_base")
    agent_baud_arg = DeclareLaunchArgument("agent_baud", default_value="115200")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="false")

    # When micro-ROS agent is off, publish static dummy wheel joints so RViz RobotModel renders wheels cleanly.
    urdf_with_agent = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "display.launch.py")),
                launch_arguments={
                    "use_joint_state_publisher": "false",
                    "joint_states_topic": "/dynamuhsim/joint_states",
                    "rviz": "false",
                }.items(),
            )
        ],
        condition=IfCondition(LaunchConfiguration("use_agent")),
        scoped=True,
    )
    urdf_without_agent = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "display.launch.py")),
                launch_arguments={"use_joint_state_publisher": "true", "rviz": "false"}.items(),
            )
        ],
        condition=UnlessCondition(LaunchConfiguration("use_agent")),
        scoped=True,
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

    use_rplidar = PythonExpression([
        "'", LaunchConfiguration("use_lidar"), "'.lower() == 'true' and '",
        LaunchConfiguration("lidar_model"), "' == 'rplidar_c1'"
    ])
    use_ydlidar = PythonExpression([
        "'", LaunchConfiguration("use_lidar"), "'.lower() == 'true' and '",
        LaunchConfiguration("lidar_model"), "' == 'ydlidar_x3'"
    ])

    rplidar_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lidar_share, "launch", "rplidar_c1.launch.py")),
                launch_arguments={
                    "use_static_tf": "false",
                    "rviz": "false",
                }.items(),
            )
        ],
        condition=IfCondition(use_rplidar),
        scoped=True,
    )

    ydlidar_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lidar_share, "launch", "ydlidar_x3.launch.py")),
                launch_arguments={
                    "use_static_tf": "false",
                    "fixed_resolution": "true",
                    "rviz": "false",
                }.items(),
            )
        ],
        condition=IfCondition(use_ydlidar),
        scoped=True,
    )

    need_camera = PythonExpression([
        "'", LaunchConfiguration("use_camera"), "'.lower() == 'true' or '",
        LaunchConfiguration("use_visual_odom"), "'.lower() == 'true'"
    ])
    use_baseline_ekf = PythonExpression([
        "'", LaunchConfiguration("use_ekf"), "'.lower() == 'true' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() != 'true'"
    ])
    use_vo_ekf = PythonExpression([
        "'", LaunchConfiguration("use_ekf"), "'.lower() == 'true' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() == 'true'"
    ])

    camera_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "camera_d435i.launch.py")),
                launch_arguments={
                    "use_urdf": "false",
                    "enable_pointcloud": LaunchConfiguration("enable_camera_pointcloud"),
                    "align_depth": LaunchConfiguration("align_camera_depth"),
                    "rviz": "false",
                }.items(),
            )
        ],
        condition=IfCondition(need_camera),
        scoped=True,
    )

    visual_odom_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "visual_odom.launch.py")),
                launch_arguments={
                    "use_camera": "false",
                    "use_urdf": "false",
                    "use_quality_gate": "true",
                }.items(),
            )
        ],
        condition=IfCondition(LaunchConfiguration("use_visual_odom")),
        scoped=True,
    )

    mecanum_odom_node = Node(
        package="dynamuhsim_bringup",
        executable="mecanum_odom_node.py",
        name="mecanum_odom_node",
        condition=IfCondition(LaunchConfiguration("use_odom")),
        parameters=[{
            "dimensions_file": dims_file,
            "publish_tf": False,
        }],
        output="screen",
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_baseline_ekf),
        parameters=[ekf_file],
        output="screen",
    )

    ekf_vo_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_vo_ekf),
        parameters=[ekf_vo_file],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", rviz_file],
        output="screen",
    )

    return LaunchDescription([
        use_lidar_arg,
        lidar_model_arg,
        use_camera_arg,
        enable_camera_pointcloud_arg,
        align_camera_depth_arg,
        use_visual_odom_arg,
        use_agent_arg,
        use_ekf_arg,
        use_odom_arg,
        agent_port_arg,
        agent_baud_arg,
        rviz_arg,
        urdf_with_agent,
        urdf_without_agent,
        agent_node,
        rplidar_launch,
        ydlidar_launch,
        camera_launch,
        visual_odom_launch,
        mecanum_odom_node,
        ekf_node,
        ekf_vo_node,
        rviz_node,
    ])
