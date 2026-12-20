#!/usr/bin/python3
"""Full DynamuhSim ROS 2 Jazzy bringup: URDF/TF, YDLIDAR X3, D435i, micro-ROS, Odom & EKF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _validate_adaptive_mode(context):
    mode = LaunchConfiguration("adaptive_odom_mode").perform(context)
    use_ekf = LaunchConfiguration("use_ekf").perform(context).lower() == "true"
    use_vo = LaunchConfiguration("use_visual_odom").perform(context).lower() == "true"
    if mode == "active" and (not use_ekf or use_vo):
        raise ValueError("adaptive_odom_mode:=active requires use_ekf:=true and use_visual_odom:=false")
    return []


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
    camera_height_arg = DeclareLaunchArgument("camera_height_m", default_value="auto")
    camera_pitch_arg = DeclareLaunchArgument("camera_pitch_deg", default_value="auto")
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
    adaptive_arg = DeclareLaunchArgument(
        "adaptive_odom_mode", default_value="shadow", choices=["off", "shadow", "active"],
        description="Shadow observes Wheel/IMU EKF. Active gives the supervisor sole odometry TF.",
    )
    adaptive_params_arg = DeclareLaunchArgument(
        "adaptive_params_file", default_value=os.path.join(bringup_share, "config", "adaptive_online.yaml"),
        description="Online matcher and supervisor timing/health parameters.",
    )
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
                    "camera_height_m": LaunchConfiguration("camera_height_m"),
                    "camera_pitch_deg": LaunchConfiguration("camera_pitch_deg"),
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
                launch_arguments={
                    "use_joint_state_publisher": "true",
                    "camera_height_m": LaunchConfiguration("camera_height_m"),
                    "camera_pitch_deg": LaunchConfiguration("camera_pitch_deg"),
                    "rviz": "false",
                }.items(),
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

    adaptive_active = PythonExpression(["'", LaunchConfiguration("adaptive_odom_mode"), "' == 'active'"])
    use_adaptive = PythonExpression([
        "(", use_baseline_ekf, ") and '", LaunchConfiguration("adaptive_odom_mode"), "' != 'off'"
    ])
    ekf_topic = PythonExpression(["'/odometry/ekf' if ", adaptive_active, " else '/odometry/filtered'"])

    adaptive_frontend = Node(
        package="dynamuhsim_bringup",
        executable="adaptive_odometry_node.py",
        condition=IfCondition(use_adaptive),
        parameters=[LaunchConfiguration("adaptive_params_file"), {
            "online": True, "mode": "d1", "scan_topic": "/scan", "prior_topic": ekf_topic,
            "odom_frame": "adaptive_odom", "prior_frame": "odom",
            "publish_tf": False, "publish_slam_scan": False,
        }],
        additional_env={"OPENBLAS_NUM_THREADS": "1"},
        output="screen",
    )
    odometry_supervisor = Node(
        package="dynamuhsim_bringup",
        executable="odometry_supervisor_node.py",
        condition=IfCondition(use_adaptive),
        parameters=[LaunchConfiguration("adaptive_params_file"), {
            "mode": LaunchConfiguration("adaptive_odom_mode"), "ekf_topic": ekf_topic,
            "output_topic": "/odometry/filtered", "adaptive_frame": "adaptive_odom",
            "odom_frame": "odom", "base_frame": "base_footprint",
        }],
        additional_env={"OPENBLAS_NUM_THREADS": "1"},
        output="screen",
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
        parameters=[ekf_file, {"publish_tf": ParameterValue(
            PythonExpression(["not ", adaptive_active]), value_type=bool,
        )}],
        remappings=[("odometry/filtered", ekf_topic)],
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
        camera_height_arg,
        camera_pitch_arg,
        enable_camera_pointcloud_arg,
        align_camera_depth_arg,
        use_visual_odom_arg,
        use_agent_arg,
        use_ekf_arg,
        use_odom_arg,
        adaptive_arg,
        adaptive_params_arg,
        OpaqueFunction(function=_validate_adaptive_mode),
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
        adaptive_frontend,
        odometry_supervisor,
        rviz_node,
    ])
