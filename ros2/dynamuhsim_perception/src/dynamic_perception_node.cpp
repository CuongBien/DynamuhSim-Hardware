#include "dynamuhsim_perception/dynamic_perception_node.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"

namespace dynamuhsim_perception
{

namespace
{

Pose2D transform_to_pose2d(const geometry_msgs::msg::Transform & tf)
{
  tf2::Quaternion q(tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  return Pose2D{tf.translation.x, tf.translation.y, yaw};
}

const char * motion_short_label(MotionState state)
{
  switch (state) {
    case MotionState::DYNAMIC:
      return "DYN";
    case MotionState::STATIC:
      return "STA";
    case MotionState::UNKNOWN:
    default:
      return "UNK";
  }
}

}  // namespace

DynamicPerceptionNode::DynamicPerceptionNode(const rclcpp::NodeOptions & options)
: Node("dynamic_perception_node", options)
{
  scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
  laser_frame_override_ = this->declare_parameter<std::string>("laser_frame_override", "");
  tracked_objects_topic_ =
    this->declare_parameter<std::string>("tracked_objects_topic", "/perception/tracked_objects");
  markers_topic_ =
    this->declare_parameter<std::string>("markers_topic", "/perception/markers");

  min_publish_hits_ = static_cast<std::uint32_t>(
    std::max<int>(1, this->declare_parameter<int>("min_publish_hits", 3)));
  max_tf_wait_s_ = this->declare_parameter<double>("max_tf_wait_s", 0.28);
  if (!std::isfinite(max_tf_wait_s_) || max_tf_wait_s_ <= 0.0 || max_tf_wait_s_ > 0.30) {
    throw std::invalid_argument("max_tf_wait_s must be in (0, 0.30]");
  }
  marker_velocity_horizon_s_ = this->declare_parameter<double>("marker_velocity_horizon_s", 1.0);
  marker_min_arrow_speed_mps_ =
    this->declare_parameter<double>("marker_min_arrow_speed_mps", 0.12);
  use_free_space_filter_ = this->declare_parameter<bool>("use_free_space_filter", true);

  ScanProcessorConfig scan_cfg;
  scan_cfg.min_range_m = this->declare_parameter<double>("scan.min_range_m", 0.15);
  scan_cfg.max_range_m = this->declare_parameter<double>("scan.max_range_m", 8.0);
  scan_cfg.filter_self_hits = this->declare_parameter<bool>("scan.filter_self_hits", true);
  scan_cfg.robot_half_length_m = this->declare_parameter<double>("scan.robot_half_length_m", 0.145);
  scan_cfg.robot_half_width_m = this->declare_parameter<double>("scan.robot_half_width_m", 0.125);
  scan_cfg.enable_deskew = this->declare_parameter<bool>("scan.enable_deskew", true);
  scan_cfg.reverse_beam_time = this->declare_parameter<bool>("scan.reverse_beam_time", false);
  scan_processor_.set_config(scan_cfg);

  ObjectDetectorConfig det_cfg;
  det_cfg.base_cluster_dist_m = this->declare_parameter<double>("detector.base_cluster_dist_m", 0.10);
  det_cfg.adaptive_range_coeff =
    this->declare_parameter<double>("detector.adaptive_range_coeff", 2.0);
  det_cfg.cluster_merge_dist_m =
    this->declare_parameter<double>("detector.cluster_merge_dist_m", 0.16);
  det_cfg.person_merge_dist_m =
    this->declare_parameter<double>("detector.person_merge_dist_m", 0.40);
  det_cfg.person_merge_max_part_diam_m =
    this->declare_parameter<double>("detector.person_merge_max_part_diam_m", 0.26);
  det_cfg.min_cluster_points = static_cast<std::size_t>(
    std::max<int>(1, this->declare_parameter<int>("detector.min_cluster_points", 5)));
  det_cfg.max_cluster_points = static_cast<std::size_t>(
    std::max<int>(10, this->declare_parameter<int>("detector.max_cluster_points", 250)));
  det_cfg.min_object_diameter_m =
    this->declare_parameter<double>("detector.min_object_diameter_m", 0.08);
  det_cfg.max_object_diameter_m =
    this->declare_parameter<double>("detector.max_object_diameter_m", 0.80);
  det_cfg.filter_flat_walls = this->declare_parameter<bool>("detector.filter_flat_walls", true);
  det_cfg.wall_min_length_m =
    this->declare_parameter<double>("detector.wall_min_length_m", 0.44);
  det_cfg.wall_max_thickness_m =
    this->declare_parameter<double>("detector.wall_max_thickness_m", 0.06);
  det_cfg.wall_max_rms_m = this->declare_parameter<double>("detector.wall_max_rms_m", 0.015);
  det_cfg.detect_occlusion = this->declare_parameter<bool>("detector.detect_occlusion", true);
  det_cfg.occlusion_jump_m = this->declare_parameter<double>("detector.occlusion_jump_m", 0.28);
  det_cfg.occlusion_beam_gap = static_cast<std::size_t>(
    std::max<int>(1, this->declare_parameter<int>("detector.occlusion_beam_gap", 14)));
  det_cfg.min_object_radius_m =
    this->declare_parameter<double>("detector.min_object_radius_m", 0.12);
  det_cfg.max_object_radius_m =
    this->declare_parameter<double>("detector.max_object_radius_m", 0.55);
  det_cfg.radius_padding_m = this->declare_parameter<double>("detector.radius_padding_m", 0.04);
  det_cfg.meas_pos_std_base_m =
    this->declare_parameter<double>("detector.meas_pos_std_base_m", 0.08);
  det_cfg.meas_pos_std_range_coeff =
    this->declare_parameter<double>("detector.meas_pos_std_range_coeff", 0.015);
  object_detector_.set_config(det_cfg);

  ObjectTrackerConfig trk_cfg;
  trk_cfg.process_noise_accel_mps2 =
    this->declare_parameter<double>("tracker.process_noise_accel_mps2", 2.0);
  trk_cfg.init_pos_std_m = this->declare_parameter<double>("tracker.init_pos_std_m", 0.15);
  trk_cfg.init_vel_std_mps = this->declare_parameter<double>("tracker.init_vel_std_mps", 1.2);
  trk_cfg.chi2_gate = this->declare_parameter<double>("tracker.chi2_gate", 18.42);
  trk_cfg.max_association_dist_m =
    this->declare_parameter<double>("tracker.max_association_dist_m", 0.70);
  trk_cfg.max_radius_diff_m =
    this->declare_parameter<double>("tracker.max_radius_diff_m", 0.45);
  trk_cfg.confirm_hits = static_cast<std::uint32_t>(
    std::max<int>(1, this->declare_parameter<int>("tracker.confirm_hits", 3)));
  trk_cfg.max_missed_tentative = static_cast<std::uint32_t>(
    std::max<int>(0, this->declare_parameter<int>("tracker.max_missed_tentative", 1)));
  trk_cfg.max_missed_static = static_cast<std::uint32_t>(
    std::max<int>(0, this->declare_parameter<int>("tracker.max_missed_static", 3)));
  trk_cfg.max_missed_confirmed = static_cast<std::uint32_t>(
    std::max<int>(0, this->declare_parameter<int>("tracker.max_missed_confirmed", 10)));
  trk_cfg.min_age_for_classification = static_cast<std::uint32_t>(
    std::max<int>(1, this->declare_parameter<int>("tracker.min_age_for_classification", 3)));
  trk_cfg.displacement_window_frames = static_cast<std::size_t>(
    std::max<int>(5, this->declare_parameter<int>("tracker.displacement_window_frames", 10)));
  trk_cfg.dynamic_speed_enter_mps =
    this->declare_parameter<double>("tracker.dynamic_speed_enter_mps", 0.14);
  trk_cfg.dynamic_speed_exit_mps =
    this->declare_parameter<double>("tracker.dynamic_speed_exit_mps", 0.07);
  trk_cfg.velocity_chi2_threshold =
    this->declare_parameter<double>("tracker.velocity_chi2_threshold", 2.5);
  trk_cfg.min_dynamic_displacement_m =
    this->declare_parameter<double>("tracker.min_dynamic_displacement_m", 0.10);
  trk_cfg.static_position_tolerance_m =
    this->declare_parameter<double>("tracker.static_position_tolerance_m", 0.06);
  trk_cfg.max_unverified_motion_s =
    this->declare_parameter<double>("tracker.max_unverified_motion_s", 0.55);
  trk_cfg.dynamic_confirm_frames = static_cast<std::uint32_t>(
    std::max<int>(1, this->declare_parameter<int>("tracker.dynamic_confirm_frames", 2)));
  trk_cfg.static_confirm_frames = static_cast<std::uint32_t>(
    std::max<int>(1, this->declare_parameter<int>("tracker.static_confirm_frames", 6)));
  trk_cfg.static_recover_frames = static_cast<std::uint32_t>(
    std::max<int>(1, this->declare_parameter<int>("tracker.static_recover_frames", 6)));
  trk_cfg.radius_ema_alpha = this->declare_parameter<double>("tracker.radius_ema_alpha", 0.35);
  trk_cfg.default_dt_s = this->declare_parameter<double>("tracker.default_dt_s", 0.10);
  trk_cfg.max_dt_s = this->declare_parameter<double>("tracker.max_dt_s", 0.50);
  object_tracker_.set_config(trk_cfg);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, sensor_qos,
    std::bind(&DynamicPerceptionNode::on_scan, this, std::placeholders::_1));
  scan_timer_ = create_wall_timer(
    std::chrono::milliseconds(5), std::bind(&DynamicPerceptionNode::process_pending_scan, this));

  objects_pub_ = this->create_publisher<dynamuhsim_perception_msgs::msg::TrackedObjectArray>(
    tracked_objects_topic_, 10);
  markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic_, 1);
  const auto points_topic =
    declare_parameter<std::string>("deskewed_scan_topic", "/perception/deskewed_scan");
  points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
    points_topic, rclcpp::QoS(5).reliable());

  RCLCPP_INFO(
    this->get_logger(),
    "DynamicPerceptionNode ready: scan=%s frame=%s -> %s, %s",
    scan_topic_.c_str(), odom_frame_.c_str(),
    tracked_objects_topic_.c_str(), markers_topic_.c_str());
}

std::optional<Pose2D> DynamicPerceptionNode::lookup_pose(
  const std::string & target_frame,
  const std::string & source_frame,
  const rclcpp::Time & stamp) const
{
  try {
    const auto tf = tf_buffer_->lookupTransform(target_frame, source_frame, stamp);
    return transform_to_pose2d(tf.transform);
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

void DynamicPerceptionNode::on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  const rclcpp::Time stamp(msg->header.stamp);
  if (stamp.nanoseconds() <= 0 || stamp <= newest_scan_stamp_) {
    return;
  }
  newest_scan_stamp_ = stamp;
  process_pending_scan();
  // Recorded TF occasionally arrives more than two scan periods late.
  // Keep a fixed-size window, with an independent wall-time deadline per scan.
  constexpr std::size_t max_pending_scans = 3U;
  if (pending_scans_.size() >= max_pending_scans) {
    pending_scans_.pop_front();
    ++dropped_scans_;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Deskew queue full; dropped scans=%zu", dropped_scans_);
  }
  pending_scans_.push_back({msg, std::chrono::steady_clock::now()});
  process_pending_scan();
}

void DynamicPerceptionNode::process_pending_scan()
{
  while (!pending_scans_.empty()) {
    const auto & scan = pending_scans_.front();
    const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - scan.received).count();
    if (elapsed > max_tf_wait_s_) {
      pending_scans_.pop_front();
      ++dropped_scans_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Deskew TF unavailable in time; dropped scans=%zu",
        dropped_scans_);
    } else if (process_scan(*scan.message)) {
      pending_scans_.pop_front();
    } else {
      break;
    }
  }
}

bool DynamicPerceptionNode::process_scan(const sensor_msgs::msg::LaserScan & msg)
{
  const auto t_cpu_start = std::chrono::steady_clock::now();
  const rclcpp::Time scan_stamp(msg.header.stamp);
  const std::string laser_frame =
    laser_frame_override_.empty() ? msg.header.frame_id : laser_frame_override_;
  if (laser_frame.empty() || msg.ranges.empty() ||
      !std::isfinite(msg.angle_min) || !std::isfinite(msg.angle_increment) ||
      msg.angle_increment == 0.0 || !std::isfinite(msg.range_min) ||
      !std::isfinite(msg.range_max) || msg.range_min < 0.0 || msg.range_max < msg.range_min)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid LaserScan geometry");
    return true;
  }

  if (!cached_base_to_laser_ || cached_laser_frame_ != laser_frame) {
    cached_base_to_laser_ = lookup_pose(base_frame_, laser_frame, rclcpp::Time(0, 0, RCL_ROS_TIME));
    if (!cached_base_to_laser_) {
      return false;
    }
    cached_laser_frame_ = laser_frame;
  }
  LaserScanInput scan_input{
    msg.angle_min, msg.angle_increment, msg.time_increment, msg.scan_time,
    msg.range_min, msg.range_max, msg.ranges};
  const auto duration = scan_processor_.scan_duration(scan_input);
  if (!duration) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid per-beam scan timing");
    return true;
  }
  const auto mid_stamp = scan_stamp + rclcpp::Duration::from_seconds(*duration / 2.0);
  const auto end_stamp = scan_stamp + rclcpp::Duration::from_seconds(*duration);
  const auto start = lookup_pose(odom_frame_, base_frame_, scan_stamp);
  const auto mid = *duration > 0.0 ? lookup_pose(odom_frame_, base_frame_, mid_stamp) : start;
  const auto end = *duration > 0.0 ? lookup_pose(odom_frame_, base_frame_, end_stamp) : start;
  if (!start || !mid || !end) {
    return false;
  }
  const auto points_odom = scan_processor_.process(
    scan_input, *start, *end, *cached_base_to_laser_, mid);

  auto detections = object_detector_.detect(points_odom, scan_input.angle_increment, scan_input.ranges.size());
  if (use_free_space_filter_) {
    local_grid_.annotate(detections);
    const Pose2D sensor_odom = ScanProcessor::compose_pose(*mid, *cached_base_to_laser_);
    local_grid_.update(sensor_odom, points_odom);
  }
  const auto tracks = object_tracker_.update(detections, mid_stamp.seconds());

  std::vector<TrackedObjectState> published_tracks;
  published_tracks.reserve(tracks.size());
  for (const auto & trk : tracks) {
    if (trk.hits >= min_publish_hits_ && trk.tracking_state != TrackingState::TENTATIVE) {
      published_tracks.push_back(trk);
    }
  }

  const auto t_cpu_end = std::chrono::steady_clock::now();
  const float proc_ms =
    std::chrono::duration<float, std::milli>(t_cpu_end - t_cpu_start).count();

  dynamuhsim_perception_msgs::msg::TrackedObjectArray out_msg;
  out_msg.header.stamp = mid_stamp;
  out_msg.header.frame_id = odom_frame_;
  out_msg.processing_time_ms = proc_ms;
  out_msg.objects.reserve(published_tracks.size());

  for (const auto & trk : published_tracks) {
    dynamuhsim_perception_msgs::msg::TrackedObject obj;
    obj.id = trk.id;
    obj.tracking_state = static_cast<std::uint8_t>(trk.tracking_state);
    obj.motion_state = static_cast<std::uint8_t>(trk.motion_state);
    obj.position.x = trk.x;
    obj.position.y = trk.y;
    obj.position.z = 0.0;
    obj.velocity.x = trk.vx;
    obj.velocity.y = trk.vy;
    obj.velocity.z = 0.0;
    obj.radius = static_cast<float>(trk.radius);
    obj.confidence = static_cast<float>(trk.confidence);
    obj.covariance = trk.covariance;
    obj.age = trk.age;
    obj.hits = trk.hits;
    obj.missed = trk.missed;
    out_msg.objects.push_back(obj);
  }

  objects_pub_->publish(out_msg);
  if (points_pub_->get_subscription_count() > 0U) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = out_msg.header;
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points_odom.size());
    if (!points_odom.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
      for (const auto & point : points_odom) {
        *x = static_cast<float>(point.x);
        *y = static_cast<float>(point.y);
        *z = 0.0F;
        ++x;
        ++y;
        ++z;
      }
    }
    points_pub_->publish(cloud);
  }
  if (markers_pub_->get_subscription_count() > 0U) {
    markers_pub_->publish(build_markers(published_tracks, mid_stamp));
  }
  return true;
}

visualization_msgs::msg::MarkerArray DynamicPerceptionNode::build_markers(
  const std::vector<TrackedObjectState> & tracks,
  const rclcpp::Time & stamp) const
{
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = odom_frame_;
  clear.header.stamp = stamp;
  // An empty namespace clears every namespace on this dedicated marker topic.
  clear.id = 0;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);

  for (const auto & trk : tracks) {
    // Keep predictions in the message for consumers, but only draw measured tracks.
    if (trk.tracking_state != TrackingState::CONFIRMED || trk.missed != 0U) {
      continue;
    }

    visualization_msgs::msg::Marker cyl;
    cyl.header.frame_id = odom_frame_;
    cyl.header.stamp = stamp;
    cyl.ns = "footprint";
    cyl.id = static_cast<int>(trk.id);
    cyl.type = visualization_msgs::msg::Marker::CYLINDER;
    cyl.action = visualization_msgs::msg::Marker::ADD;
    cyl.pose.position.x = trk.x;
    cyl.pose.position.y = trk.y;
    cyl.pose.position.z = 0.22;
    cyl.pose.orientation.w = 1.0;
    cyl.scale.x = static_cast<double>(2.0 * trk.radius);
    cyl.scale.y = static_cast<double>(2.0 * trk.radius);
    cyl.scale.z = 0.44;
    if (trk.motion_state == MotionState::DYNAMIC) {
      cyl.color.r = 0.95f;
      cyl.color.g = 0.20f;
      cyl.color.b = 0.20f;
      cyl.color.a = 0.65f;
    } else if (trk.motion_state == MotionState::STATIC) {
      cyl.color.r = 0.15f;
      cyl.color.g = 0.70f;
      cyl.color.b = 0.90f;
      cyl.color.a = 0.45f;
    } else {
      cyl.color.r = 0.95f;
      cyl.color.g = 0.80f;
      cyl.color.b = 0.15f;
      cyl.color.a = 0.55f;
    }
    cyl.lifetime = rclcpp::Duration::from_seconds(0.35);
    array.markers.push_back(cyl);

    const double speed = std::hypot(trk.vx, trk.vy);
    if (trk.motion_state == MotionState::DYNAMIC && speed >= marker_min_arrow_speed_mps_) {
      visualization_msgs::msg::Marker arrow;
      arrow.header.frame_id = odom_frame_;
      arrow.header.stamp = stamp;
      arrow.ns = "velocity";
      arrow.id = static_cast<int>(trk.id);
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point p0;
      p0.x = trk.x;
      p0.y = trk.y;
      p0.z = 0.30;
      geometry_msgs::msg::Point p1;
      p1.x = trk.x + trk.vx * marker_velocity_horizon_s_;
      p1.y = trk.y + trk.vy * marker_velocity_horizon_s_;
      p1.z = 0.30;
      arrow.points = {p0, p1};
      arrow.scale.x = 0.04;
      arrow.scale.y = 0.09;
      arrow.scale.z = 0.10;
      arrow.color.r = 1.0f;
      arrow.color.g = 0.15f;
      arrow.color.b = 0.15f;
      arrow.color.a = 0.95f;
      arrow.lifetime = rclcpp::Duration::from_seconds(0.35);
      array.markers.push_back(arrow);
    }

    visualization_msgs::msg::Marker text;
    text.header.frame_id = odom_frame_;
    text.header.stamp = stamp;
    text.ns = "label";
    text.id = static_cast<int>(trk.id);
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = trk.x;
    text.pose.position.y = trk.y;
    text.pose.position.z = 0.62;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.16;
    text.color.r = 1.0f;
    text.color.g = 1.0f;
    text.color.b = 1.0f;
    text.color.a = 0.95f;
    std::ostringstream ss;
    ss << "#" << trk.id << " " << motion_short_label(trk.motion_state);
    if (trk.motion_state == MotionState::DYNAMIC) {
      ss << " " << std::fixed << std::setprecision(2) << speed << "m/s";
    }
    text.text = ss.str();
    text.lifetime = rclcpp::Duration::from_seconds(0.35);
    array.markers.push_back(text);
  }

  return array;
}

}  // namespace dynamuhsim_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<dynamuhsim_perception::DynamicPerceptionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
