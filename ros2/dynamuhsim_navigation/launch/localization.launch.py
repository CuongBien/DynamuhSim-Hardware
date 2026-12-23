"""Launch E05 localization on a saved map with wheel odometry and YDLIDAR X3."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    navigation_share = Path(get_package_share_directory("dynamuhsim_navigation"))
    bringup_share = Path(get_package_share_directory("dynamuhsim_bringup"))
    lidar_share = Path(get_package_share_directory("dynamuhsim_lidar"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))

    wheel_odom = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup_share / "launch/wheel_odom.launch.py")),
            launch_arguments={
                "use_agent": LaunchConfiguration("use_agent"),
                "publish_tf": PythonExpression([
                    "'false' if '", LaunchConfiguration("use_ekf"), "' == 'true' else 'true'"
                ]),
            }.items(),
        ),
    ])

    use_baseline_ekf = PythonExpression([
        "'", LaunchConfiguration("use_ekf"), "'.lower() == 'true' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() != 'true'"
    ])
    use_vo_ekf = PythonExpression([
        "'", LaunchConfiguration("use_ekf"), "'.lower() == 'true' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() == 'true'"
    ])

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_baseline_ekf),
        parameters=[str(bringup_share / "config/ekf.yaml")],
        output="screen",
    )

    ekf_vo_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_vo_ekf),
        parameters=[str(bringup_share / "config/ekf_vo.yaml")],
        output="screen",
    )

    visual_odom = GroupAction(
        condition=IfCondition(use_vo_ekf),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup_share / "launch/visual_odom.launch.py")),
                launch_arguments={
                    "use_camera": "true",
                    "use_urdf": "false",
                    "use_quality_gate": "true",
                    "enable_pointcloud": "false",
                }.items(),
            ),
        ],
    )

    use_standalone_camera = PythonExpression([
        "('", LaunchConfiguration("use_camera"), "'.lower() == 'true' or '",
        LaunchConfiguration("use_depth_costmap"), "'.lower() == 'true') and not (",
        "'", LaunchConfiguration("use_ekf"), "'.lower() == 'true' and '",
        LaunchConfiguration("use_visual_odom"), "'.lower() == 'true')"
    ])

    camera_only = GroupAction(
        condition=IfCondition(use_standalone_camera),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup_share / "launch/camera_d435i.launch.py")),
                launch_arguments={
                    "use_urdf": "false",
                    "enable_pointcloud": "false",
                    "align_depth": "true",  # people detection needs depth aligned to colour
                    "rviz": "false",
                }.items(),
            ),
        ],
    )

    depth_cloud_filter = Node(
        package="dynamuhsim_navigation",
        executable="rgbd_obstacle_cloud_node",
        name="rgbd_obstacle_cloud_node",
        condition=IfCondition(LaunchConfiguration("use_depth_costmap")),
        parameters=[str(navigation_share / "config/rgbd_obstacle_cloud.yaml")],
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

    rplidar = GroupAction(
        condition=IfCondition(use_rplidar),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(lidar_share / "launch/rplidar_c1.launch.py")),
                launch_arguments={
                    "use_static_tf": "false",
                    "rviz": "false",
                }.items(),
            ),
        ],
    )

    ydlidar = GroupAction(
        condition=IfCondition(use_ydlidar),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(lidar_share / "launch/ydlidar_x3.launch.py")),
                launch_arguments={
                    "use_static_tf": "false",
                    "fixed_resolution": "true",
                    "rviz": "false",
                }.items(),
            ),
        ],
    )

    localization = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_share / "launch/localization_launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "params_file": str(navigation_share / "config/localization.yaml"),
                "use_sim_time": "false",
                "autostart": "true",
                "use_composition": "False",
            }.items(),
        ),
    ])

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", str(navigation_share / "rviz/localization.rviz")],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("map", description="Absolute path to a saved occupancy map YAML."),
        DeclareLaunchArgument("use_agent", default_value="true"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument(
            "lidar_model",
            default_value="rplidar_c1",
            choices=["rplidar_c1", "ydlidar_x3"],
            description="Mounted LiDAR driver preset ('rplidar_c1' or 'ydlidar_x3').",
        ),
        DeclareLaunchArgument("use_ekf", default_value="true"),
        DeclareLaunchArgument(
            "use_visual_odom",
            default_value="false",
            description="Fuse /visual/odom_validated (vx, vy) into EKF when use_ekf:=true.",
        ),
        DeclareLaunchArgument("use_camera", default_value="false"),
        DeclareLaunchArgument(
            "use_depth_costmap",
            default_value="false",
            description="Start D435i PointCloud2 + PCL obstacle filter for E08.2 Voxel Costmap.",
        ),
        DeclareLaunchArgument("rviz", default_value="true"),
        wheel_odom,
        visual_odom,
        camera_only,
        depth_cloud_filter,
        ekf_node,
        ekf_vo_node,
        rplidar,
        ydlidar,
        localization,
        rviz,
    ])
