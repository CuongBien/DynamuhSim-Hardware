/**
 * @file rgbd_obstacle_cloud_node.cpp
 * @brief E08.2A/E RGB-D PointCloud2 filtering pipeline for Nav2 VoxelLayer & Collision Monitor.
 *
 * Converts D435i PointCloud2 into two lightweight clouds in `base_footprint`:
 *   1) `/camera/obstacles_cloud`: voxelized, self-filtered, hybrid RANSAC ground-removed,
 *      radius-denoised, and temporally validated obstacle points for VoxelLayer + Collision Monitor.
 *   2) `/camera/clearing_cloud`: voxelized, self-filtered points (including floor
 *      and background) for VoxelLayer raytrace clearing without phantom floor marks.
 *
 * E08.2E Robustness features:
 *   - Camera loss, duplicate/frozen timestamp, and stale frame watchdog (stops obstacle
 *     output on fault so Nav2 CollisionMonitor source_timeout fail-safes cleanly)
 *   - Multi-frame confirmation on startup and camera recovery before resuming output
 *   - Invalid/NaN washout & glare/noise spike detection with ground-plane cache fallback
 *   - Multi-frame spatial consistency filter to suppress transient single-frame glare speckles
 *   - `/diagnostics` health reporting (`diagnostic_msgs/DiagnosticArray`)
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include <Eigen/Core>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/ModelCoefficients.h>
#include <pcl/common/common.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "traversability_grid.hpp"

namespace dynamuhsim_navigation
{

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
using CloudPtr = CloudT::Ptr;

class RgbdObstacleCloudNode : public rclcpp::Node
{
public:
  RgbdObstacleCloudNode()
  : Node("rgbd_obstacle_cloud_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    declareAndLoadParams();
    startup_time_ = this->now();
    last_diag_pub_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    obstacles_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(obstacles_topic_, pub_qos);
    clearing_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(clearing_topic_, pub_qos);
    diag_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(diagnostics_topic_, 5);

    if (enable_ground_grid_) {
      ground_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/traversability/local_grid", 2);
      edges_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/traversability/edge_evidence", 2);
    }
    cloud_sub_.reset();
    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    if (use_depth_image_) {
      depth_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        depth_info_topic_, sub_qos,
        std::bind(&RgbdObstacleCloudNode::onCameraInfo, this, std::placeholders::_1));
      depth_img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        depth_image_topic_, sub_qos,
        std::bind(&RgbdObstacleCloudNode::onDepthImage, this, std::placeholders::_1));
    } else {
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, sub_qos,
        std::bind(&RgbdObstacleCloudNode::onCloud, this, std::placeholders::_1));
    }

    const double wd_hz = std::max(1.0, watchdog_hz_);
    watchdog_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(1.0 / wd_hz)),
      std::bind(&RgbdObstacleCloudNode::onWatchdog, this));

    RCLCPP_INFO(
      this->get_logger(),
      "RGB-D obstacle filter ready: %s (stride=%d) -> %s (clear=%s), frame=%s, range=[%.2f, %.2f]m, "
      "z=[%.3f, %.2f]m, leaf=%.3fm, temporal=%s, timeout=%.2fs",
      use_depth_image_ ? depth_image_topic_.c_str() : input_topic_.c_str(),
      use_depth_image_ ? depth_stride_ : 1,
      obstacles_topic_.c_str(), clearing_topic_.c_str(),
      target_frame_.c_str(), min_range_m_, max_range_m_,
      ground_clearance_m_, max_obstacle_height_m_, voxel_leaf_m_,
      temporal_consistency_enabled_ ? "on" : "off", camera_timeout_sec_);
  }

private:
  void declareAndLoadParams()
  {
    use_depth_image_ = this->declare_parameter<bool>("use_depth_image", true);
    enable_ground_grid_ = this->declare_parameter<bool>("enable_ground_grid", false);
    depth_image_topic_ = this->declare_parameter<std::string>("depth_image_topic", "/camera/camera/depth/image_rect_raw");
    depth_info_topic_ = this->declare_parameter<std::string>("depth_info_topic", "/camera/camera/depth/camera_info");
    depth_stride_ = this->declare_parameter<int>("depth_stride", 2);
    input_topic_ = this->declare_parameter<std::string>("input_topic", "/camera/camera/depth/color/points");
    obstacles_topic_ = this->declare_parameter<std::string>("obstacles_topic", "/camera/obstacles_cloud");
    clearing_topic_ = this->declare_parameter<std::string>("clearing_topic", "/camera/clearing_cloud");
    diagnostics_topic_ = this->declare_parameter<std::string>("diagnostics_topic", "/diagnostics");
    target_frame_ = this->declare_parameter<std::string>("target_frame", "base_footprint");

    max_rate_hz_ = this->declare_parameter<double>("max_rate_hz", 15.0);
    tf_timeout_sec_ = this->declare_parameter<double>("tf_timeout_sec", 0.05);

    min_range_m_ = this->declare_parameter<double>("min_range_m", 0.20);
    max_range_m_ = this->declare_parameter<double>("max_range_m", 3.00);
    clearing_max_range_m_ = this->declare_parameter<double>("clearing_max_range_m", 6.00);
    voxel_leaf_m_ = this->declare_parameter<double>("voxel_leaf_m", 0.025);
    clearing_voxel_leaf_m_ = this->declare_parameter<double>("clearing_voxel_leaf_m", 0.035);

    self_x_min_m_ = this->declare_parameter<double>("self_x_min_m", -0.16);
    self_x_max_m_ = this->declare_parameter<double>("self_x_max_m", 0.17);
    self_y_min_m_ = this->declare_parameter<double>("self_y_min_m", -0.14);
    self_y_max_m_ = this->declare_parameter<double>("self_y_max_m", 0.14);
    self_z_min_m_ = this->declare_parameter<double>("self_z_min_m", -0.05);
    self_z_max_m_ = this->declare_parameter<double>("self_z_max_m", 0.34);

    ground_candidate_min_z_ = this->declare_parameter<double>("ground_candidate_min_z", -0.08);
    ground_candidate_max_z_ = this->declare_parameter<double>("ground_candidate_max_z", 0.06);
    ground_ransac_dist_m_ = this->declare_parameter<double>("ground_ransac_dist_m", 0.025);
    max_ground_tilt_deg_ = this->declare_parameter<double>("max_ground_tilt_deg", 8.0);
    max_ground_offset_m_ = this->declare_parameter<double>("max_ground_offset_m", 0.06);
    min_ground_points_ = this->declare_parameter<int>("min_ground_points", 80);
    ground_clearance_m_ = this->declare_parameter<double>("ground_clearance_m", 0.032);
    fallback_ground_z_ = this->declare_parameter<double>("fallback_ground_z", 0.035);
    min_abs_z_m_ = this->declare_parameter<double>("min_abs_z_m", 0.028);
    ground_plane_cache_sec_ = this->declare_parameter<double>("ground_plane_cache_sec", 2.0);

    max_obstacle_height_m_ = this->declare_parameter<double>("max_obstacle_height_m", 0.32);
    clearing_min_z_ = this->declare_parameter<double>("clearing_min_z", -0.10);
    clearing_max_z_ = this->declare_parameter<double>("clearing_max_z", 2.80);

    outlier_radius_m_ = this->declare_parameter<double>("outlier_radius_m", 0.07);
    outlier_min_neighbors_ = this->declare_parameter<int>("outlier_min_neighbors", 3);

    // E08.2E Robustness parameters
    watchdog_hz_ = this->declare_parameter<double>("watchdog_hz", 5.0);
    startup_grace_sec_ = this->declare_parameter<double>("startup_grace_sec", 3.0);
    camera_timeout_sec_ = this->declare_parameter<double>("camera_timeout_sec", 1.0);
    max_input_age_sec_ = this->declare_parameter<double>("max_input_age_sec", 0.75);
    stale_clear_delay_sec_ = this->declare_parameter<double>("stale_clear_delay_sec", 4.0);
    publish_empty_on_fault_ = this->declare_parameter<bool>("publish_empty_on_fault", false);
    clear_voxels_on_sustained_loss_ = this->declare_parameter<bool>("clear_voxels_on_sustained_loss", false);

    min_valid_input_points_ = this->declare_parameter<int>("min_valid_input_points", 300);
    min_valid_input_ratio_ = this->declare_parameter<double>("min_valid_input_ratio", 0.005);
    max_obstacle_points_ = this->declare_parameter<int>("max_obstacle_points", 8000);

    temporal_consistency_enabled_ = this->declare_parameter<bool>("temporal_consistency_enabled", true);
    temporal_cell_m_ = this->declare_parameter<double>("temporal_cell_m", 0.06);
    temporal_window_sec_ = this->declare_parameter<double>("temporal_window_sec", 1.00);
    diagnostics_period_sec_ = this->declare_parameter<double>("diagnostics_period_sec", 1.0);
  }

  bool beginFrameCheck(
    const std_msgs::msg::Header & hdr, const rclcpp::Time & now, rclcpp::Time & stamp)
  {
    stamp = rclcpp::Time(hdr.stamp, this->get_clock()->get_clock_type());

    if (has_input_stamp_ && stamp == last_input_stamp_) {
      ++dropped_frames_;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Duplicate camera timestamp %.3f ignored (possible frozen driver).", stamp.seconds());
      return false;
    }
    last_input_stamp_ = stamp;
    has_input_stamp_ = true;

    if (max_input_age_sec_ > 0.0) {
      const double age = (now - stamp).seconds();
      if (age > max_input_age_sec_) {
        ++dropped_frames_;
        setHealth("DEGRADED_STALE_FRAME", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 3000,
          "Dropping stale camera frame (age=%.2fs > %.2fs).", age, max_input_age_sec_);
        if (publish_empty_on_fault_) {
          publishEmptyObstacles(now);
        }
        return false;
      }
    }

    has_rx_ = true;
    last_rx_time_ = now;
    cleared_on_loss_ = false;

    if (max_rate_hz_ > 0.0 && has_processed_stamp_) {
      const double dt = (stamp - last_processed_stamp_).seconds();
      if (dt >= 0.0 && dt < (0.85 / max_rate_hz_)) {
        return false;
      }
    }
    return true;
  }

  void onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
  {
    const double fx = msg->k[0];
    const double fy = msg->k[4];
    if (fx <= 1.0 || fy <= 1.0) {
      return;
    }
    cam_fx_ = static_cast<float>(fx);
    cam_fy_ = static_cast<float>(fy);
    cam_cx_ = static_cast<float>(msg->k[2]);
    cam_cy_ = static_cast<float>(msg->k[5]);
    camera_info_frame_ = msg->header.frame_id;
    camera_info_width_ = msg->width;
    camera_info_height_ = msg->height;
    has_camera_info_ = true;
  }

  void onDepthImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    const rclcpp::Time now = this->now();
    rclcpp::Time stamp;
    if (!beginFrameCheck(msg->header, now, stamp)) {
      return;
    }
    if (!has_camera_info_ || (enable_ground_grid_ &&
      (camera_info_frame_ != msg->header.frame_id || camera_info_width_ != msg->width ||
      camera_info_height_ != msg->height)))
    {
      if (enable_ground_grid_) {
        setHealth("DEGRADED_DEPTH_CALIBRATION", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      }
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Waiting for %s intrinsics before projecting depth image.", depth_info_topic_.c_str());
      return;
    }
    if (msg->width == 0 || msg->height == 0 ||
        msg->data.size() < static_cast<size_t>(msg->height) * msg->step)
    {
      ++dropped_frames_;
      last_raw_points_ = 0;
      last_valid_points_ = 0;
      last_valid_ratio_ = 0.0;
      resetTemporalHistory();
      setHealth("DEGRADED_EMPTY_INPUT", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      if (publish_empty_on_fault_) {
        publishEmptyObstacles(msg->header.stamp);
      }
      return;
    }

    const bool is_u16 = (msg->encoding == "16UC1" || msg->encoding == "mono16");
    const bool is_f32 = (msg->encoding == "32FC1");
    if (!is_u16 && !is_f32) {
      ++dropped_frames_;
      setHealth("DEGRADED_DEPTH_ENCODING", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Unsupported depth image encoding '%s' (expected 16UC1 or 32FC1).", msg->encoding.c_str());
      return;
    }

    const size_t pixel_bytes = is_u16 ? sizeof(uint16_t) : sizeof(float);
    if (msg->step < static_cast<size_t>(msg->width) * pixel_bytes ||
      msg->step % pixel_bytes != 0 || msg->is_bigendian)
    {
      ++dropped_frames_;
      setHealth("DEGRADED_DEPTH_LAYOUT", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      return;
    }

    const uint32_t stride = static_cast<uint32_t>(std::max(1, depth_stride_));
    const uint32_t est_pts = ((msg->height + stride - 1) / stride) * ((msg->width + stride - 1) / stride);

    CloudPtr clr_range(new CloudT());
    CloudPtr obs_range(new CloudT());
    clr_range->reserve(est_pts);
    obs_range->reserve(est_pts / 2 + 1);

    const float min_z = static_cast<float>(min_range_m_);
    const float max_obs_z = static_cast<float>(max_range_m_);
    const float max_clr_z = static_cast<float>(clearing_max_range_m_);
    const float inv_fx = 1.0f / cam_fx_;
    const float inv_fy = 1.0f / cam_fy_;

    size_t total_sampled = 0;
    size_t valid_raw_points = 0;

    for (uint32_t v = 0; v < msg->height; v += stride) {
      const uint8_t * row_bytes = msg->data.data() + static_cast<size_t>(v) * msg->step;
      const float py_norm = (static_cast<float>(v) - cam_cy_) * inv_fy;
      if (is_u16) {
        const uint16_t * row = reinterpret_cast<const uint16_t *>(row_bytes);
        for (uint32_t u = 0; u < msg->width; u += stride) {
          ++total_sampled;
          const uint16_t d_mm = row[u];
          if (d_mm == 0) {
            continue;
          }
          const float z = static_cast<float>(d_mm) * 0.001f;
          ++valid_raw_points;
          if (z < min_z || z > max_clr_z) {
            continue;
          }
          PointT pt;
          pt.x = (static_cast<float>(u) - cam_cx_) * inv_fx * z;
          pt.y = py_norm * z;
          pt.z = z;
          clr_range->push_back(pt);
          if (z <= max_obs_z) {
            obs_range->push_back(pt);
          }
        }
      } else {
        const float * row = reinterpret_cast<const float *>(row_bytes);
        for (uint32_t u = 0; u < msg->width; u += stride) {
          ++total_sampled;
          const float z = row[u];
          if (!std::isfinite(z) || z <= 0.0f) {
            continue;
          }
          ++valid_raw_points;
          if (z < min_z || z > max_clr_z) {
            continue;
          }
          PointT pt;
          pt.x = (static_cast<float>(u) - cam_cx_) * inv_fx * z;
          pt.y = py_norm * z;
          pt.z = z;
          clr_range->push_back(pt);
          if (z <= max_obs_z) {
            obs_range->push_back(pt);
          }
        }
      }
    }

    processExtractedRanges(
      obs_range, clr_range, msg->header, stamp, now, total_sampled, valid_raw_points);
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    const rclcpp::Time now = this->now();
    rclcpp::Time stamp;
    if (!beginFrameCheck(msg->header, now, stamp)) {
      return;
    }

    CloudPtr raw(new CloudT());
    pcl::fromROSMsg(*msg, *raw);

    if (raw->empty()) {
      ++dropped_frames_;
      last_raw_points_ = 0;
      last_valid_points_ = 0;
      last_valid_ratio_ = 0.0;
      resetTemporalHistory();
      setHealth("DEGRADED_EMPTY_INPUT", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      if (publish_empty_on_fault_) {
        publishEmptyObstacles(msg->header.stamp);
      }
      return;
    }

    CloudPtr clr_range(new CloudT());
    CloudPtr obs_range(new CloudT());
    size_t valid_raw_points = 0;
    extractValidSensorRanges(raw, obs_range, clr_range, valid_raw_points);
    processExtractedRanges(
      obs_range, clr_range, msg->header, stamp, now, raw->size(), valid_raw_points);
  }

  void processExtractedRanges(
    const CloudPtr & obs_range,
    const CloudPtr & clr_range,
    const std_msgs::msg::Header & hdr,
    const rclcpp::Time & stamp,
    const rclcpp::Time & now,
    size_t raw_points,
    size_t valid_raw_points)
  {
    last_raw_points_ = raw_points;
    last_valid_points_ = valid_raw_points;
    last_valid_ratio_ = last_raw_points_ > 0
      ? static_cast<double>(valid_raw_points) / static_cast<double>(last_raw_points_)
      : 0.0;

    if (static_cast<int>(valid_raw_points) < min_valid_input_points_ ||
        last_valid_ratio_ < min_valid_input_ratio_)
    {
      ++dropped_frames_;
      resetTemporalHistory();
      setHealth("DEGRADED_LOW_VALID_DEPTH", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Low valid depth coverage (%zu / %zu = %.2f%%); suppressing obstacle cloud and falling back.",
        valid_raw_points, last_raw_points_, last_valid_ratio_ * 100.0);
      if (publish_empty_on_fault_) {
        publishEmptyObstacles(hdr.stamp);
      }
      return;
    }

    CloudPtr obs_sensor = voxelize(obs_range, voxel_leaf_m_);
    CloudPtr clr_sensor = voxelize(clr_range, clearing_voxel_leaf_m_);

    CloudPtr obs_base(new CloudT());
    CloudPtr clr_base(new CloudT());
    if (!transformToTarget(obs_sensor, hdr, obs_base) ||
        !transformToTarget(clr_sensor, hdr, clr_base))
    {
      ++dropped_frames_;
      resetTemporalHistory();
      setHealth("DEGRADED_TF_UNAVAILABLE", diagnostic_msgs::msg::DiagnosticStatus::ERROR, now);
      if (publish_empty_on_fault_) {
        publishEmptyObstacles(now);
      }
      return;
    }
    last_processed_stamp_ = stamp;
    has_processed_stamp_ = true;

    CloudPtr bounded(new CloudT());
    CloudPtr clearing(new CloudT());
    filterSelfAndBounds(obs_base, ground_candidate_min_z_, max_obstacle_height_m_, bounded);
    filterSelfAndBounds(clr_base, clearing_min_z_, clearing_max_z_, clearing);

    std::optional<GroundPlane> fresh_plane;
    CloudPtr denoised = removeGroundAndNoise(bounded, now, fresh_plane);

    if (max_obstacle_points_ > 0 && static_cast<int>(denoised->size()) > max_obstacle_points_) {
      ++dropped_frames_;
      ++noise_spikes_;
      resetTemporalHistory();
      setHealth("DEGRADED_NOISE_SPIKE", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Abnormal obstacle point spike (%zu > %d, possible glare/washout); suppressing marking.",
        denoised->size(), max_obstacle_points_);
      if (publish_empty_on_fault_) {
        publishEmptyObstacles(hdr.stamp);
      }
      return;
    }

    if (!temporal_consistency_enabled_ && !has_prev_cells_) {
      // Even with temporal filter disabled, confirm 2 valid frames after fault/startup.
      has_prev_cells_ = true;
      prev_cells_time_ = now;
      last_obstacle_points_ = 0;
      last_clearing_points_ = 0;
      setHealth("RECOVERING", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      return;
    }

    const bool had_history = has_prev_cells_ &&
      (now - prev_cells_time_).seconds() <= temporal_window_sec_;
    CloudPtr obstacles = applyTemporalFilter(denoised, now);
    if (temporal_consistency_enabled_ && !had_history) {
      last_obstacle_points_ = 0;
      last_clearing_points_ = 0;
      setHealth("RECOVERING", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      return;
    }

    last_obstacle_points_ = obstacles->size();
    last_clearing_points_ = clearing->size();

    publishCloud(*obstacles_pub_, *obstacles, hdr.stamp);
    publishCloud(*clearing_pub_, *clearing, hdr.stamp);

    if (enable_ground_grid_) {
      publishGroundEvidence(bounded, clr_range, obstacles, hdr, fresh_plane);
    }

    const uint8_t diag_level = (ground_mode_ == "FALLBACK_Z")
      ? diagnostic_msgs::msg::DiagnosticStatus::WARN
      : diagnostic_msgs::msg::DiagnosticStatus::OK;
    setHealth("HEALTHY", diag_level, now);
  }


  void publishGroundEvidence(
    const CloudPtr & bounded, const CloudPtr & returns, const CloudPtr & obstacles,
    const std_msgs::msg::Header & hdr, const std::optional<GroundPlane> & fresh_plane)
  {
    std::optional<GroundPoint> sensor;
    CloudPtr raw_base(new CloudT());
    CloudPtr valid_base(new CloudT());
    if (fresh_plane && transformToTarget(returns, hdr, raw_base, &sensor)) {
      // The obstacle self-filter includes a cable margin outside the safety
      // footprint. Keep real floor observations there for classifyGround,
      // which still requires support from the freshly measured ground plane.
      // Obstacles continue to use the self-filtered cloud.
      valid_base = raw_base;
    } else {
      valid_base = bounded;
    }
    publishGroundGrids(
      classifyGround(valid_base->points, obstacles->points, fresh_plane, sensor), hdr.stamp);
  }

  void publishGroundGrids(GroundGrid result, const builtin_interfaces::msg::Time & stamp)
  {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = target_frame_;
    msg.info.resolution = GroundGrid::resolution;
    msg.info.width = GroundGrid::width;
    msg.info.height = GroundGrid::height;
    msg.info.origin.position.x = GroundGrid::origin_x;
    msg.info.origin.position.y = GroundGrid::origin_y;
    msg.info.origin.orientation.w = 1.0;
    msg.data = std::move(result.state);
    ground_grid_pub_->publish(msg);
    msg.data = std::move(result.edges);
    edges_pub_->publish(msg);
  }

  void onWatchdog()
  {
    const rclcpp::Time now = this->now();
    const double since_rx = has_rx_
      ? (now - last_rx_time_).seconds()
      : (now - startup_time_).seconds();

    if (!has_rx_ && since_rx <= startup_grace_sec_) {
      setHealth("WAITING_FOR_CAMERA", diagnostic_msgs::msg::DiagnosticStatus::WARN, now);
      if (publish_empty_on_fault_) {
        publishEmptyObstacles(now);
      }
      return;
    }

    if (!has_rx_ || since_rx > camera_timeout_sec_) {
      resetTemporalHistory();
      has_cached_plane_ = false;
      ground_mode_ = "NONE";
      last_obstacle_points_ = 0;

      setHealth("CAMERA_LOST", diagnostic_msgs::msg::DiagnosticStatus::ERROR, now);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "D435i point cloud timeout (%.2fs without frames); fallback=%s.",
        since_rx, publish_empty_on_fault_ ? "empty_heartbeat" : "fail_stop");

      if (publish_empty_on_fault_) {
        publishEmptyObstacles(now);
      }

      if (clear_voxels_on_sustained_loss_ && has_rx_ &&
          since_rx >= stale_clear_delay_sec_ && !cleared_on_loss_)
      {
        CloudPtr sweep = buildFallbackClearingCloud();
        last_clearing_points_ = sweep->size();
        publishCloud(*clearing_pub_, *sweep, now);
        cleared_on_loss_ = true;
        RCLCPP_WARN(
          this->get_logger(),
          "Sustained camera loss (%.1fs); published %zu-point FOV sweep to clear stale depth voxels.",
          since_rx, sweep->size());
      }
      return;
    }

    if (diagnostics_period_sec_ > 0.0 &&
        (last_diag_pub_time_.nanoseconds() == 0 ||
         (now - last_diag_pub_time_).seconds() >= diagnostics_period_sec_))
    {
      publishDiagnostics(now);
    }
  }

  void extractValidSensorRanges(
    const CloudPtr & raw,
    const CloudPtr & obs_range,
    const CloudPtr & clr_range,
    size_t & valid_raw_points) const
  {
    valid_raw_points = 0;
    clr_range->reserve(raw->size());
    obs_range->reserve(raw->size() / 2 + 1);
    const float min_z = static_cast<float>(min_range_m_);
    const float max_obs_z = static_cast<float>(max_range_m_);
    const float max_clr_z = static_cast<float>(clearing_max_range_m_);

    for (const auto & p : raw->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.z <= 0.0f) {
        continue;
      }
      ++valid_raw_points;
      if (p.z < min_z || p.z > max_clr_z) {
        continue;
      }
      clr_range->push_back(p);
      if (p.z <= max_obs_z) {
        obs_range->push_back(p);
      }
    }
  }

  CloudPtr voxelize(const CloudPtr & in, double leaf_m) const
  {
    if (in->empty() || leaf_m <= 0.0) {
      return in;
    }
    CloudPtr out(new CloudT());
    pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(in);
    const float leaf = static_cast<float>(leaf_m);
    vg.setLeafSize(leaf, leaf, leaf);
    vg.filter(*out);
    return out;
  }

  bool transformToTarget(
    const CloudPtr & in, const std_msgs::msg::Header & hdr, CloudPtr & out,
    std::optional<GroundPoint> * sensor_origin = nullptr)
  {
    if (in->empty()) {
      return true;
    }
    if (hdr.frame_id == target_frame_) {
      *out = *in;
      return true;
    }
    try {
      geometry_msgs::msg::TransformStamped tf;
      const bool stamped = tf_buffer_.canTransform(
        target_frame_, hdr.frame_id, tf2_ros::fromMsg(hdr.stamp),
        tf2::durationFromSec(tf_timeout_sec_));
      if (stamped) {
        tf = tf_buffer_.lookupTransform(target_frame_, hdr.frame_id, tf2_ros::fromMsg(hdr.stamp));
      } else {
        tf = tf_buffer_.lookupTransform(target_frame_, hdr.frame_id, tf2::TimePointZero);
      }
      pcl_ros::transformPointCloud(*in, *out, tf);
      if (sensor_origin && stamped) {
        const auto & t = tf.transform.translation;
        *sensor_origin = GroundPoint{
          static_cast<float>(t.x), static_cast<float>(t.y), static_cast<float>(t.z)};
      }
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "TF %s <- %s unavailable: %s", target_frame_.c_str(), hdr.frame_id.c_str(), ex.what());
      return false;
    }
  }

  bool isInsideRobot(const PointT & p) const
  {
    return p.x >= self_x_min_m_ && p.x <= self_x_max_m_ &&
           p.y >= self_y_min_m_ && p.y <= self_y_max_m_ &&
           p.z >= self_z_min_m_ && p.z <= self_z_max_m_;
  }

  void filterSelfAndBounds(
    const CloudPtr & in, double z_min, double z_max, CloudPtr & out) const
  {
    out->reserve(in->size());
    for (const auto & p : in->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      if (isInsideRobot(p) || p.z < z_min || p.z > z_max) {
        continue;
      }
      out->push_back(p);
    }
  }

  bool fitGroundPlane(
    const CloudPtr & bounded, float & a, float & b, float & c, float & d) const
  {
    CloudPtr candidates(new CloudT());
    candidates->reserve(bounded->size());
    for (const auto & p : bounded->points) {
      if (p.z >= ground_candidate_min_z_ && p.z <= ground_candidate_max_z_) {
        candidates->push_back(p);
      }
    }
    if (static_cast<int>(candidates->size()) < min_ground_points_) {
      return false;
    }

    pcl::SACSegmentation<PointT> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(80);
    seg.setDistanceThreshold(ground_ransac_dist_m_);
    seg.setAxis(Eigen::Vector3f(0.0f, 0.0f, 1.0f));
    const double max_tilt_rad = max_ground_tilt_deg_ * M_PI / 180.0;
    seg.setEpsAngle(max_tilt_rad);
    seg.setInputCloud(candidates);

    pcl::PointIndices inliers;
    pcl::ModelCoefficients coeffs;
    seg.segment(inliers, coeffs);
    if (coeffs.values.size() != 4 || static_cast<int>(inliers.indices.size()) < min_ground_points_) {
      return false;
    }

    a = coeffs.values[0];
    b = coeffs.values[1];
    c = coeffs.values[2];
    d = coeffs.values[3];
    const float norm = std::sqrt(a * a + b * b + c * c);
    if (norm < 1e-5f) {
      return false;
    }
    const float sign = (c >= 0.0f) ? 1.0f : -1.0f;
    a *= sign / norm;
    b *= sign / norm;
    c *= sign / norm;
    d *= sign / norm;

    if (c < static_cast<float>(std::cos(max_tilt_rad))) {
      return false;
    }
    const float origin_z = -d / c;
    return std::fabs(origin_z) <= static_cast<float>(max_ground_offset_m_);
  }

  CloudPtr removeGroundAndNoise(
    const CloudPtr & bounded, const rclcpp::Time & now, std::optional<GroundPlane> & fresh_plane)
  {
    CloudPtr non_ground(new CloudT());
    if (bounded->empty()) {
      return non_ground;
    }
    non_ground->reserve(bounded->size());

    float a = 0.0f, b = 0.0f, c = 1.0f, d = 0.0f;
    bool use_plane = fitGroundPlane(bounded, a, b, c, d);
    if (use_plane) {
      fresh_plane = GroundPlane{a, b, c, d};
      cached_a_ = a;
      cached_b_ = b;
      cached_c_ = c;
      cached_d_ = d;
      last_plane_time_ = now;
      has_cached_plane_ = true;
      ground_mode_ = "RANSAC_OK";
    } else if (has_cached_plane_ && (now - last_plane_time_).seconds() <= ground_plane_cache_sec_) {
      a = cached_a_;
      b = cached_b_;
      c = cached_c_;
      d = cached_d_;
      use_plane = true;
      ground_mode_ = "CACHED_PLANE";
    } else {
      ground_mode_ = "FALLBACK_Z";
    }

    const float clearance = static_cast<float>(ground_clearance_m_);
    const float fallback_z = static_cast<float>(fallback_ground_z_);
    const float min_abs_z = static_cast<float>(min_abs_z_m_);

    for (const auto & p : bounded->points) {
      if (p.z < min_abs_z) {
        continue;
      }
      const float height = use_plane ? (a * p.x + b * p.y + c * p.z + d) : p.z;
      const float thresh = use_plane ? clearance : fallback_z;
      if (height >= thresh) {
        non_ground->push_back(p);
      }
    }

    if (non_ground->empty() || outlier_min_neighbors_ <= 0 || outlier_radius_m_ <= 0.0) {
      return non_ground;
    }

    CloudPtr denoised(new CloudT());
    pcl::RadiusOutlierRemoval<PointT> ror;
    ror.setInputCloud(non_ground);
    ror.setRadiusSearch(outlier_radius_m_);
    ror.setMinNeighborsInRadius(outlier_min_neighbors_);
    ror.filter(*denoised);
    return denoised;
  }

  static uint64_t packCell(int32_t ix, int32_t iy, int32_t iz)
  {
    const uint64_t ux = static_cast<uint64_t>(ix + (1 << 20)) & 0x1FFFFFULL;
    const uint64_t uy = static_cast<uint64_t>(iy + (1 << 20)) & 0x1FFFFFULL;
    const uint64_t uz = static_cast<uint64_t>(iz + (1 << 20)) & 0x1FFFFFULL;
    return (ux << 42) | (uy << 21) | uz;
  }

  void resetTemporalHistory()
  {
    prev_cells_.clear();
    has_prev_cells_ = false;
  }

  CloudPtr applyTemporalFilter(const CloudPtr & in, const rclcpp::Time & now)
  {
    if (!temporal_consistency_enabled_ || temporal_cell_m_ <= 0.0) {
      return in;
    }

    CloudPtr out(new CloudT());
    if (in->empty()) {
      prev_cells_.clear();
      prev_cells_time_ = now;
      has_prev_cells_ = true;
      return out;
    }

    const float inv_cell = 1.0f / static_cast<float>(temporal_cell_m_);
    std::unordered_set<uint64_t> current_cells;
    current_cells.reserve(in->size());

    const bool history_valid = has_prev_cells_ &&
      (now - prev_cells_time_).seconds() <= temporal_window_sec_;

    out->reserve(in->size());
    for (const auto & p : in->points) {
      const int32_t ix = static_cast<int32_t>(std::floor(p.x * inv_cell));
      const int32_t iy = static_cast<int32_t>(std::floor(p.y * inv_cell));
      const int32_t iz = static_cast<int32_t>(std::floor(p.z * inv_cell));
      current_cells.insert(packCell(ix, iy, iz));

      if (!history_valid) {
        continue;
      }

      bool matched = false;
      for (int32_t dx = -1; dx <= 1 && !matched; ++dx) {
        for (int32_t dy = -1; dy <= 1 && !matched; ++dy) {
          for (int32_t dz = -1; dz <= 1; ++dz) {
            if (prev_cells_.count(packCell(ix + dx, iy + dy, iz + dz)) > 0) {
              matched = true;
              break;
            }
          }
        }
      }
      if (matched) {
        out->push_back(p);
      }
    }

    prev_cells_ = std::move(current_cells);
    prev_cells_time_ = now;
    has_prev_cells_ = true;
    return out;
  }

  CloudPtr buildFallbackClearingCloud() const
  {
    CloudPtr sweep(new CloudT());
    const double r = std::max(0.5, max_range_m_);
    // D435i ~87 deg horizontal FOV (~[-0.75, +0.75] rad), plus vertical sweep covering voxel layers
    for (double yaw = -0.78; yaw <= 0.781; yaw += 0.06) {
      for (double z = 0.00; z <= max_obstacle_height_m_ + 0.02; z += 0.08) {
        PointT pt;
        pt.x = static_cast<float>(0.075 + r * std::cos(yaw));
        pt.y = static_cast<float>(r * std::sin(yaw));
        pt.z = static_cast<float>(z);
        sweep->push_back(pt);
      }
    }
    return sweep;
  }

  void publishEmptyObstacles(const builtin_interfaces::msg::Time & stamp) const
  {
    CloudT empty;
    publishCloud(*obstacles_pub_, empty, stamp);
  }

  void publishCloud(
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2> & pub,
    const CloudT & cloud, const builtin_interfaces::msg::Time & stamp) const
  {
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(cloud, out);
    out.header.frame_id = target_frame_;
    out.header.stamp = stamp;
    pub.publish(out);
  }

  void setHealth(const std::string & state, uint8_t level, const rclcpp::Time & now)
  {
    const bool changed = (state != health_state_ || level != health_level_);
    health_state_ = state;
    health_level_ = level;
    if (changed && enable_ground_grid_ && state != "HEALTHY") {
      publishGroundGrids(GroundGrid{}, now);
    }

    if (changed ||
        last_diag_pub_time_.nanoseconds() == 0 ||
        (now - last_diag_pub_time_).seconds() >= diagnostics_period_sec_)
    {
      publishDiagnostics(now);
    }
  }

  static diagnostic_msgs::msg::KeyValue makeKv(const std::string & k, const std::string & v)
  {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = k;
    kv.value = v;
    return kv;
  }

  static std::string fmtDouble(double val, int prec = 3)
  {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << val;
    return oss.str();
  }

  void publishDiagnostics(const rclcpp::Time & now)
  {
    last_diag_pub_time_ = now;
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now;

    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "rgbd_obstacle_cloud_node: Perception Health";
    st.hardware_id = "realsense_d435i";
    st.level = health_level_;
    st.message = health_state_ + " (" + ground_mode_ + ")";

    const double cam_age = has_rx_ ? (now - last_rx_time_).seconds() : -1.0;
    st.values.push_back(makeKv("state", health_state_));
    st.values.push_back(makeKv("ground_mode", ground_mode_));
    st.values.push_back(makeKv("raw_points", std::to_string(last_raw_points_)));
    st.values.push_back(makeKv("valid_points", std::to_string(last_valid_points_)));
    st.values.push_back(makeKv("valid_ratio", fmtDouble(last_valid_ratio_, 4)));
    st.values.push_back(makeKv("obstacle_points", std::to_string(last_obstacle_points_)));
    st.values.push_back(makeKv("clearing_points", std::to_string(last_clearing_points_)));
    st.values.push_back(makeKv("camera_age_sec", fmtDouble(cam_age, 2)));
    st.values.push_back(makeKv("dropped_frames", std::to_string(dropped_frames_)));
    st.values.push_back(makeKv("noise_spikes", std::to_string(noise_spikes_)));

    arr.status.push_back(std::move(st));
    diag_pub_->publish(arr);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_img_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacles_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr ground_grid_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr edges_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  rclcpp::Time startup_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_rx_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_input_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_processed_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_plane_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_diag_pub_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time prev_cells_time_{0, 0, RCL_ROS_TIME};

  bool has_rx_{false};
  bool has_input_stamp_{false};
  bool has_processed_stamp_{false};
  bool has_cached_plane_{false};
  bool has_prev_cells_{false};
  bool cleared_on_loss_{false};

  float cached_a_{0.0f}, cached_b_{0.0f}, cached_c_{1.0f}, cached_d_{0.0f};
  std::unordered_set<uint64_t> prev_cells_;

  std::string health_state_{"INITIALIZING"};
  std::string ground_mode_{"NONE"};
  uint8_t health_level_{diagnostic_msgs::msg::DiagnosticStatus::WARN};
  size_t last_raw_points_{0};
  size_t last_valid_points_{0};
  double last_valid_ratio_{0.0};
  size_t last_obstacle_points_{0};
  size_t last_clearing_points_{0};
  uint64_t dropped_frames_{0};
  uint64_t noise_spikes_{0};

  bool has_camera_info_{false};
  std::string camera_info_frame_;
  uint32_t camera_info_width_{0}, camera_info_height_{0};
  float cam_fx_{0.0f}, cam_fy_{0.0f}, cam_cx_{0.0f}, cam_cy_{0.0f};

  std::string input_topic_;
  bool use_depth_image_{true};
  bool enable_ground_grid_{false};
  std::string depth_image_topic_;
  std::string depth_info_topic_;
  int depth_stride_{2};
  std::string obstacles_topic_;
  std::string clearing_topic_;
  std::string diagnostics_topic_;
  std::string target_frame_;
  double max_rate_hz_{15.0};
  double tf_timeout_sec_{0.05};
  double min_range_m_{0.20};
  double max_range_m_{3.00};
  double clearing_max_range_m_{6.00};
  double voxel_leaf_m_{0.025};
  double clearing_voxel_leaf_m_{0.035};
  double self_x_min_m_{-0.16};
  double self_x_max_m_{0.17};
  double self_y_min_m_{-0.14};
  double self_y_max_m_{0.14};
  double self_z_min_m_{-0.05};
  double self_z_max_m_{0.34};
  double ground_candidate_min_z_{-0.08};
  double ground_candidate_max_z_{0.06};
  double ground_ransac_dist_m_{0.025};
  double max_ground_tilt_deg_{8.0};
  double max_ground_offset_m_{0.06};
  int min_ground_points_{80};
  double ground_clearance_m_{0.032};
  double fallback_ground_z_{0.035};
  double min_abs_z_m_{0.028};
  double ground_plane_cache_sec_{2.0};
  double max_obstacle_height_m_{0.32};
  double clearing_min_z_{-0.10};
  double clearing_max_z_{2.80};
  double outlier_radius_m_{0.07};
  int outlier_min_neighbors_{3};

  double watchdog_hz_{5.0};
  double startup_grace_sec_{3.0};
  double camera_timeout_sec_{1.0};
  double max_input_age_sec_{0.75};
  double stale_clear_delay_sec_{4.0};
  bool publish_empty_on_fault_{false};
  bool clear_voxels_on_sustained_loss_{false};
  int min_valid_input_points_{300};
  double min_valid_input_ratio_{0.005};
  int max_obstacle_points_{8000};
  bool temporal_consistency_enabled_{true};
  double temporal_cell_m_{0.06};
  double temporal_window_sec_{1.00};
  double diagnostics_period_sec_{1.0};
};

}  // namespace dynamuhsim_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dynamuhsim_navigation::RgbdObstacleCloudNode>());
  rclcpp::shutdown();
  return 0;
}
