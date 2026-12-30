"""Unit checks for E08.2 RGB-D obstacle cloud and VoxelLayer costmap configs."""
from pathlib import Path
import yaml


NAV_ROOT = Path(__file__).resolve().parents[1]


def test_rgbd_obstacle_cloud_yaml_bounds():
    cfg = yaml.safe_load((NAV_ROOT / "config/rgbd_obstacle_cloud.yaml").read_text())
    cm_cfg = yaml.safe_load((NAV_ROOT / "config/depth_voxel_costmap.yaml").read_text())
    vl = cm_cfg["local_costmap"]["local_costmap"]["ros__parameters"]["voxel_layer"]
    p = cfg["rgbd_obstacle_cloud_node"]["ros__parameters"]
    assert p["target_frame"] == "base_footprint"
    assert p["use_depth_image"] is True
    assert p["depth_stride"] >= 1
    assert p["self_x_min_m"] <= -0.1275 and p["self_x_max_m"] >= 0.1275
    assert p["self_y_min_m"] <= -0.110 and p["self_y_max_m"] >= 0.110
    assert p["clearing_max_range_m"] > p["max_range_m"]
    assert p["min_abs_z_m"] > vl["origin_z"] + vl["z_resolution"]
    assert vl["depth_mark"]["min_obstacle_height"] > vl["origin_z"] + vl["z_resolution"]
    assert p["clearing_voxel_leaf_m"] <= 0.05
    assert p["clearing_max_z"] >= 2.5
    assert 0.02 <= p["ground_clearance_m"] <= 0.06
    assert 0.30 <= p["max_obstacle_height_m"] <= 0.36
    assert vl["unknown_threshold"] == vl["z_voxels"]
    assert vl["origin_z"] + vl["z_voxels"] * vl["z_resolution"] >= p["max_obstacle_height_m"]
    assert vl["depth_mark"]["max_obstacle_height"] == p["max_obstacle_height_m"]
    assert cm_cfg["collision_monitor"]["ros__parameters"]["depth_points"]["max_height"] == p["max_obstacle_height_m"]
    assert p["outlier_min_neighbors"] >= 3
    assert p["camera_timeout_sec"] > 0.0
    assert p["stale_clear_delay_sec"] > p["camera_timeout_sec"]
    assert p["min_valid_input_points"] >= 100
    assert 0.0 < p["min_valid_input_ratio"] <= 0.1
    assert p["max_obstacle_points"] >= 2000
    assert isinstance(p["temporal_consistency_enabled"], bool)
    assert p["publish_empty_on_fault"] is False
    assert p["clear_voxels_on_sustained_loss"] is False


def test_depth_voxel_costmap_yaml_fusion_split():
    cfg = yaml.safe_load((NAV_ROOT / "config/depth_voxel_costmap.yaml").read_text())
    p = cfg["local_costmap"]["local_costmap"]["ros__parameters"]
    assert p["plugins"] == ["obstacle_layer", "voxel_layer", "inflation_layer"]
    assert 0.1825 <= p["inflation_layer"]["inflation_radius"] <= 0.20
    assert p["inflation_layer"]["cost_scaling_factor"] >= 10.0
    g_inf = cfg["global_costmap"]["global_costmap"]["ros__parameters"]["inflation_layer"]
    assert 0.1825 <= g_inf["inflation_radius"] <= 0.20
    vl = p["voxel_layer"]
    assert vl["plugin"] == "nav2_costmap_2d::VoxelLayer"
    assert vl["combination_method"] == 1
    assert vl["depth_mark"]["marking"] is True and vl["depth_mark"]["clearing"] is False
    assert vl["depth_clear"]["marking"] is False and vl["depth_clear"]["clearing"] is True
    assert vl["depth_clear"]["raytrace_max_range"] >= 4.0
    assert vl["depth_mark"]["sensor_frame"] == "camera_depth_optical_frame"
    assert vl["depth_clear"]["sensor_frame"] == "camera_depth_optical_frame"
    cm = cfg["collision_monitor"]["ros__parameters"]
    assert cm["source_timeout"] <= 0.5
    assert cm["observation_sources"] == ["scan", "depth_points"]
    assert cm["depth_points"]["type"] == "pointcloud"
    assert cm["depth_points"]["topic"] == "/camera/obstacles_cloud"
    assert cm["depth_points"]["enabled"] is True


def test_use_depth_costmap_defaults_false_in_launches():
    for rel in (
        "launch/navigation.launch.py",
        "launch/localization.launch.py",
        "launch/rviz_navigation.launch.py",
        "launch/costmap_check.launch.py",
    ):
        src = (NAV_ROOT / rel).read_text()
        assert "use_depth_costmap" in src
        assert 'default_value="false"' in src


def test_camera_images_are_not_lost_between_processes():
    """The default shared memory of Fast DDS is smaller than one colour image, which lost up to half of them."""
    import xml.etree.ElementTree as ET
    bringup = NAV_ROOT.parent / "dynamuhsim_bringup"
    size = ET.parse(bringup / "config/camera_dds.xml").find(".//{http://www.eprosima.com}segment_size")
    assert int(size.text) >= 8 * 640 * 480 * 3
    # Fast DDS 2 of Jazzy ignores the FASTDDS_ spelling without a message.
    assert '"FASTRTPS_DEFAULT_PROFILES_FILE": os.path.join(bringup_share, "config", "camera_dds.xml")' in (
        bringup / "launch/camera_d435i.launch.py").read_text()
    cfg = yaml.safe_load((NAV_ROOT / "config/rgbd_obstacle_cloud.yaml").read_text())
    assert cfg["rgbd_obstacle_cloud_node"]["ros__parameters"]["max_rate_hz"] >= 15.0


def test_sensor_programs_restart_after_a_crash():
    ros2 = NAV_ROOT.parent
    for path, count in (("dynamuhsim_bringup/launch/camera_d435i.launch.py", 1), ("dynamuhsim_lidar/launch/rplidar_c1.launch.py", 1),
                        ("dynamuhsim_navigation/launch/navigation.launch.py", 1), ("mecanum_social_grid/launch/social_depth.launch.py", 4)):
        assert (ros2 / path).read_text().count("respawn=True") == count, path
