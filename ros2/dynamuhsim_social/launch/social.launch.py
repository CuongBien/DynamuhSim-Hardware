"""Chuỗi người cho Winding Through / SocialPredictionCritic. KHÔNG khởi chạy driver, camera, LiDAR, E09 hay Nav2.

Cần E09.3 human_detector_node đang chạy (dynamuhsim_perception dynamic_perception.launch.py) để có
/perception/human_detections. Thường được navigation.launch.py include khi social_mode != off.

Topic (namespace /social):
  /perception/human_detections (E09.3) -> human_tracker -> /social/tracks -> trajectory_predictor (CVM)
      -> /social/predictions (critic MPPI đọc)
  /scan -> leg_pose_tracker -> /social/leg_tracks (vị trí + yaw thân) -> human_tracker
  /scan -> human_scan_filter -> /scan_static                                  (local costmap)
  /camera/obstacles_cloud -> human_cloud_filter -> /camera/obstacles_cloud_static (local costmap)
collision_monitor và global costmap vẫn đọc /scan và /camera/obstacles_cloud THÔ.

Lưu ý: /perception/deskewed_scan của E09.1 là PointCloud2, không dùng được cho leg_pose_tracker (cần LaserScan).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(v: str) -> bool:
    return str(v).lower() in ("1", "true", "yes", "on")


def launch_setup(context):
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    cfg = get("params_file") or os.path.join(get_package_share_directory("dynamuhsim_social"), "config", "social.yaml")
    sim = {"use_sim_time": _truthy(get("use_sim_time"))}
    log_dir = os.path.expanduser(get("log_dir")) if get("log_dir") else ""
    log = (lambda name: {"log_csv": os.path.join(log_dir, name)}) if log_dir else (lambda name: {})
    use_legs = _truthy(get("use_leg_tracker"))

    nodes = []
    if use_legs:
        nodes.append(Node(
            package="dynamuhsim_social", executable="leg_pose_tracker", name="leg_pose_tracker", namespace="social",
            output="screen", parameters=[cfg, sim, log("legs.csv")], remappings=[("scan", get("scan_topic"))]))
    nodes.append(Node(
        package="dynamuhsim_social", executable="human_tracker", name="human_tracker", namespace="social",
        output="screen",
        parameters=[cfg, sim, log("tracks.csv"), {"lidar_input": "leg_tracks" if use_legs else "clusters"}],
        remappings=[("detections", get("detections_topic")), ("scan", get("scan_topic"))]))
    nodes.append(Node(
        package="dynamuhsim_social", executable="cvm_predictor", name="trajectory_predictor", namespace="social",
        output="screen", parameters=[cfg, sim, log("predictions.csv")]))
    if _truthy(get("use_scan_filter")):
        nodes.append(Node(
            package="dynamuhsim_social", executable="human_scan_filter", name="human_scan_filter",
            namespace="social", output="screen", parameters=[cfg, sim],
            remappings=[("scan", get("scan_topic")), ("scan_out", "/scan_static")]))
    if _truthy(get("use_cloud_filter")):
        nodes.append(Node(
            package="dynamuhsim_social", executable="human_cloud_filter", name="human_cloud_filter",
            namespace="social", output="screen", parameters=[cfg, sim],
            remappings=[("cloud", "/camera/obstacles_cloud"), ("cloud_out", "/camera/obstacles_cloud_static")]))
    return nodes


def generate_launch_description():
    args = {
        "use_leg_tracker": ("true", "LiDAR 2D: cặp chân + hướng thân (Gao et al. JIRS 2025) cho WindingCritic"),
        "use_scan_filter": ("true", "xuất /scan_static (đã xóa người) cho local costmap"),
        "use_cloud_filter": ("true", "xuất /camera/obstacles_cloud_static (đã xóa người) cho local costmap"),
        "detections_topic": ("/perception/human_detections", "đầu ra E09.3"),
        "scan_topic": ("/scan", "LaserScan thô của RPLIDAR C1"),
        "params_file": ("", "mặc định: share/dynamuhsim_social/config/social.yaml"),
        "log_dir": ("", "thư mục ghi legs.csv, tracks.csv, predictions.csv cho một lượt thử"),
        "use_sim_time": ("false", ""),
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()]
        + [OpaqueFunction(function=launch_setup)])
