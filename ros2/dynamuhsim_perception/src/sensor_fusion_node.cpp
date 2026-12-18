#include "dynamuhsim_perception/sensor_fusion_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.hpp>

namespace dynamuhsim_perception
{
namespace
{

builtin_interfaces::msg::Time seconds_to_ros_time(double stamp_s)
{
  builtin_interfaces::msg::Time t;
  if (!std::isfinite(stamp_s) || stamp_s <= 0.0) {
    return t;
  }
  const double sec_floor = std::floor(stamp_s);
  const std::int64_t sec = static_cast<std::int64_t>(sec_floor);
  const std::int64_t nsec = static_cast<std::int64_t>(
    std::llround((stamp_s - sec_floor) * 1e9));
  t.sec = static_cast<std::int32_t>(sec + (nsec >= 1000000000LL ? 1LL : 0LL));
  t.nanosec = static_cast<std::uint32_t>(nsec >= 1000000000LL ? nsec - 1000000000LL : nsec);
  return t;
}

std::string motion_label(MotionState state)
{
  switch (state) {
    case MotionState::STATIC:
      return "STAT";
    case MotionState::DYNAMIC:
      return "DYN";
    default:
      return "UNK";
  }
}

}  // namespace

SensorFusionNode::SensorFusionNode(const rclcpp::NodeOptions & options)
: Node("sensor_fusion_node", options)
{
  tracked_objects_topic_ = declare_parameter<std::string>(
    "tracked_objects_topic", "/perception/tracked_objects");
  human_detections_topic_ = declare_parameter<std::string>(
    "human_detections_topic", "/perception/human_detections");
  fused_objects_topic_ = declare_parameter<std::string>(
    "fused_objects_topic", "/perception/fused_objects");
  fused_markers_topic_ = declare_parameter<std::string>(
    "fused_markers_topic", "/perception/fused_markers");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");

  reorder_delay_s_ = std::max(0.0, declare_parameter<double>("reorder_delay_s", 0.035));
  camera_horizontal_fov_rad_ = declare_parameter<double>("camera_horizontal_fov_rad", 1.15);
  tf_timeout_s_ = std::max(0.0, declare_parameter<double>("tf_timeout_s", 0.02));
  marker_velocity_horizon_s_ = declare_parameter<double>("marker_velocity_horizon_s", 1.0);
  marker_min_arrow_speed_mps_ = declare_parameter<double>("marker_min_arrow_speed_mps", 0.12);
  publish_tentative_ = declare_parameter<bool>("publish_tentative", false);

  SensorFusionConfig cfg;
  cfg.process_noise_accel_mps2 = declare_parameter<double>("fusion.process_noise_accel_mps2", 2.0);
  cfg.init_pos_std_m = declare_parameter<double>("fusion.init_pos_std_m", 0.18);
  cfg.init_vel_std_mps = declare_parameter<double>("fusion.init_vel_std_mps", 1.2);
  cfg.max_dt_s = declare_parameter<double>("fusion.max_dt_s", 1.50);
  cfg.max_out_of_order_s = declare_parameter<double>("fusion.max_out_of_order_s", 0.20);
  cfg.lidar_pos_std_floor_m = declare_parameter<double>("fusion.lidar_pos_std_floor_m", 0.05);
  cfg.camera_lateral_std_base_m = declare_parameter<double>("fusion.camera_lateral_std_base_m", 0.03);
  cfg.camera_lateral_std_per_m = declare_parameter<double>("fusion.camera_lateral_std_per_m", 0.015);
  cfg.camera_depth_std_base_m = declare_parameter<double>("fusion.camera_depth_std_base_m", 0.03);
  cfg.camera_depth_std_quad_coeff = declare_parameter<double>("fusion.camera_depth_std_quad_coeff", 0.012);
  cfg.camera_min_depth_m = declare_parameter<double>("fusion.camera_min_depth_m", 0.25);
  cfg.camera_max_depth_m = declare_parameter<double>("fusion.camera_max_depth_m", 8.0);
  cfg.lidar_chi2_gate = declare_parameter<double>("fusion.lidar_chi2_gate", 18.42);
  cfg.lidar_max_assoc_dist_m = declare_parameter<double>("fusion.lidar_max_assoc_dist_m", 0.80);
  cfg.camera_chi2_gate = declare_parameter<double>("fusion.camera_chi2_gate", 18.42);
  cfg.camera_max_assoc_dist_m = declare_parameter<double>("fusion.camera_max_assoc_dist_m", 0.85);
  cfg.person_match_bonus = declare_parameter<double>("fusion.person_match_bonus", 1.5);
  cfg.enable_many_to_one = declare_parameter<bool>("fusion.enable_many_to_one", true);
  cfg.person_merge_radius_m = declare_parameter<double>("fusion.person_merge_radius_m", 0.58);
  cfg.max_person_span_m = declare_parameter<double>("fusion.max_person_span_m", 0.75);
  cfg.min_person_radius_m = declare_parameter<double>("fusion.min_person_radius_m", 0.22);
  cfg.max_person_radius_m = declare_parameter<double>("fusion.max_person_radius_m", 0.42);
  cfg.default_person_radius_m = declare_parameter<double>("fusion.default_person_radius_m", 0.28);
  cfg.semantic_ema_alpha = declare_parameter<double>("fusion.semantic_ema_alpha", 0.35);
  cfg.semantic_confirm_threshold = declare_parameter<double>("fusion.semantic_confirm_threshold", 0.45);
  cfg.semantic_demote_threshold = declare_parameter<double>("fusion.semantic_demote_threshold", 0.25);
  cfg.camera_fov_decay_grace_s = declare_parameter<double>("fusion.camera_fov_decay_grace_s", 1.20);
  cfg.camera_fov_decay_rate_per_s = declare_parameter<double>("fusion.camera_fov_decay_rate_per_s", 0.28);
  cfg.camera_out_fov_decay_rate_per_s = declare_parameter<double>("fusion.camera_out_fov_decay_rate_per_s", 0.02);
  cfg.confirm_hits = static_cast<std::uint32_t>(
    std::max(1, static_cast<int>(declare_parameter<int>("fusion.confirm_hits", 3))));
  cfg.camera_confirm_hits = static_cast<std::uint32_t>(
    std::max(1, static_cast<int>(declare_parameter<int>("fusion.camera_confirm_hits", 2))));
  cfg.source_active_timeout_s = declare_parameter<double>("fusion.source_active_timeout_s", 0.45);
  cfg.coasted_after_s = declare_parameter<double>("fusion.coasted_after_s", 0.25);
  cfg.max_missed_tentative_s = declare_parameter<double>("fusion.max_missed_tentative_s", 0.40);
  cfg.max_missed_static_s = declare_parameter<double>("fusion.max_missed_static_s", 0.65);
  cfg.max_missed_confirmed_s = declare_parameter<double>("fusion.max_missed_confirmed_s", 1.20);
  cfg.dynamic_speed_enter_mps = declare_parameter<double>("fusion.dynamic_speed_enter_mps", 0.14);
  cfg.dynamic_speed_exit_mps = declare_parameter<double>("fusion.dynamic_speed_exit_mps", 0.07);
  cfg.min_dynamic_displacement_m = declare_parameter<double>("fusion.min_dynamic_displacement_m", 0.12);
  cfg.static_position_tolerance_m = declare_parameter<double>("fusion.static_position_tolerance_m", 0.07);
  fusion_.set_config(cfg);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  lidar_sub_ = create_subscription<dynamuhsim_perception_msgs::msg::TrackedObjectArray>(
    tracked_objects_topic_, rclcpp::QoS(10).reliable(),
    std::bind(&SensorFusionNode::on_lidar_tracks, this, std::placeholders::_1));
  camera_sub_ = create_subscription<dynamuhsim_perception_msgs::msg::HumanDetectionArray>(
    human_detections_topic_, rclcpp::QoS(10).reliable(),
    std::bind(&SensorFusionNode::on_human_detections, this, std::placeholders::_1));

  fused_pub_ = create_publisher<dynamuhsim_perception_msgs::msg::FusedObjectArray>(
    fused_objects_topic_, rclcpp::QoS(10).reliable());
  markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    fused_markers_topic_, rclcpp::QoS(5).reliable());

  flush_timer_ = create_wall_timer(
    std::chrono::milliseconds(10),
    std::bind(&SensorFusionNode::flush_queue, this));

  RCLCPP_INFO(
    get_logger(),
    "SensorFusionNode ready: lidar=%s + camera=%s -> %s",
    tracked_objects_topic_.c_str(),
    human_detections_topic_.c_str(),
    fused_objects_topic_.c_str());
}

void SensorFusionNode::on_lidar_tracks(
  dynamuhsim_perception_msgs::msg::TrackedObjectArray::ConstSharedPtr msg)
{
  const double stamp_s = rclcpp::Time(msg->header.stamp).seconds();
  if (!std::isfinite(stamp_s) || stamp_s <= 0.0) {
    return;
  }
  QueuedEvent ev;
  ev.kind = QueuedEvent::Kind::LIDAR;
  ev.stamp_s = stamp_s;
  ev.received = std::chrono::steady_clock::now();
  ev.lidar_msg = std::move(msg);
  queue_.push_back(std::move(ev));
  flush_queue();
}

void SensorFusionNode::on_human_detections(
  dynamuhsim_perception_msgs::msg::HumanDetectionArray::ConstSharedPtr msg)
{
  const double stamp_s = rclcpp::Time(msg->header.stamp).seconds();
  if (!std::isfinite(stamp_s) || stamp_s <= 0.0) {
    return;
  }
  QueuedEvent ev;
  ev.kind = QueuedEvent::Kind::CAMERA;
  ev.stamp_s = stamp_s;
  ev.received = std::chrono::steady_clock::now();
  ev.camera_msg = std::move(msg);
  queue_.push_back(std::move(ev));
  flush_queue();
}

std::optional<CameraFov2D> SensorFusionNode::lookup_camera_fov(
  const std::string & camera_frame,
  const rclcpp::Time & stamp) const
{
  if (camera_frame.empty() || !tf_buffer_) {
    return std::nullopt;
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(
      odom_frame_, camera_frame, stamp,
      tf2::durationFromSec(tf_timeout_s_));
    const tf2::Quaternion q(
      tf.transform.rotation.x,
      tf.transform.rotation.y,
      tf.transform.rotation.z,
      tf.transform.rotation.w);
    const tf2::Matrix3x3 rot(q);
    // Optical Z axis (column 2 of rotation matrix) points forward in the image plane.
    const tf2::Vector3 fwd = rot.getColumn(2);
    CameraFov2D fov;
    fov.x = tf.transform.translation.x;
    fov.y = tf.transform.translation.y;
    fov.yaw = std::atan2(fwd.y(), fwd.x());
    fov.horizontal_fov_rad = camera_horizontal_fov_rad_;
    fov.min_range_m = fusion_.config().camera_min_depth_m;
    fov.max_range_m = fusion_.config().camera_max_depth_m;
    return fov;
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

void SensorFusionNode::flush_queue()
{
  if (queue_.empty()) {
    return;
  }

  std::stable_sort(
    queue_.begin(), queue_.end(),
    [](const QueuedEvent & a, const QueuedEvent & b) {
      return a.stamp_s < b.stamp_s;
    });

  const auto now = std::chrono::steady_clock::now();
  std::size_t processed_count = 0U;

  for (const auto & ev : queue_) {
    const double wait_s = std::chrono::duration<double>(now - ev.received).count();
    if (wait_s < reorder_delay_s_ && queue_.size() - processed_count < 4U) {
      break;
    }

    const auto t0 = std::chrono::steady_clock::now();
    std::vector<FusedObjectState> state;
    rclcpp::Time stamp(0, 0, RCL_ROS_TIME);

    if (ev.kind == QueuedEvent::Kind::LIDAR && ev.lidar_msg) {
      stamp = rclcpp::Time(ev.lidar_msg->header.stamp);
      std::vector<LidarTrackObservation> obs;
      obs.reserve(ev.lidar_msg->objects.size());
      for (const auto & m : ev.lidar_msg->objects) {
        LidarTrackObservation o;
        o.lidar_id = m.id;
        o.tracking_state = static_cast<TrackingState>(m.tracking_state);
        o.motion_state = static_cast<MotionState>(m.motion_state);
        o.x = m.position.x;
        o.y = m.position.y;
        o.vx = m.velocity.x;
        o.vy = m.velocity.y;
        o.radius = m.radius;
        o.confidence = m.confidence;
        o.covariance = m.covariance;
        o.age = m.age;
        o.hits = m.hits;
        o.missed = m.missed;
        obs.push_back(std::move(o));
      }
      state = fusion_.ingest_lidar(obs, ev.stamp_s);
    } else if (ev.kind == QueuedEvent::Kind::CAMERA && ev.camera_msg) {
      stamp = rclcpp::Time(ev.camera_msg->header.stamp);
      std::vector<CameraHumanObservation> dets;
      dets.reserve(ev.camera_msg->detections.size());
      for (const auto & m : ev.camera_msg->detections) {
        CameraHumanObservation d;
        d.class_id = m.class_id;
        d.class_name = m.class_name;
        d.confidence = m.confidence;
        d.x = m.position_odom.x;
        d.y = m.position_odom.y;
        d.depth_m = m.depth_m;
        d.valid_depth_samples = m.valid_depth_samples;
        d.has_odom_pose = m.has_odom_pose;
        dets.push_back(std::move(d));
      }
      const auto fov = lookup_camera_fov(ev.camera_msg->camera_frame_id, stamp);
      state = fusion_.ingest_camera(dets, ev.stamp_s, fov);
    }

    const auto t1 = std::chrono::steady_clock::now();
    const float proc_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();
    publish_fused(state, stamp, proc_ms);
    ++processed_count;
  }

  if (processed_count > 0U) {
    queue_.erase(queue_.begin(), queue_.begin() + static_cast<std::ptrdiff_t>(processed_count));
  }
}

void SensorFusionNode::publish_fused(
  const std::vector<FusedObjectState> & objects,
  const rclcpp::Time & stamp,
  float processing_ms)
{
  dynamuhsim_perception_msgs::msg::FusedObjectArray out;
  out.header.stamp = stamp;
  out.header.frame_id = odom_frame_;
  out.processing_time_ms = processing_ms;

  const double now_s = stamp.seconds();
  std::vector<FusedObjectState> published_objects;
  published_objects.reserve(objects.size());

  for (const auto & obj : objects) {
    if (!publish_tentative_ && obj.tracking_state == TrackingState::TENTATIVE) {
      continue;
    }
    published_objects.push_back(obj);

    dynamuhsim_perception_msgs::msg::FusedObject msg;
    msg.id = obj.id;
    msg.class_id = static_cast<std::uint8_t>(obj.class_id);
    msg.class_name = obj.class_name;
    msg.tracking_state = static_cast<std::uint8_t>(obj.tracking_state);
    msg.motion_state = static_cast<std::uint8_t>(obj.motion_state);
    msg.source_mask = obj.source_mask;
    if ((obj.source_mask & kSourceLidar) != 0U) {
      msg.sources.push_back("LIDAR");
    }
    if ((obj.source_mask & kSourceRgbd) != 0U) {
      msg.sources.push_back("RGBD");
    }
    msg.position.x = obj.x;
    msg.position.y = obj.y;
    msg.position.z = 0.0;
    msg.velocity.x = obj.vx;
    msg.velocity.y = obj.vy;
    msg.velocity.z = 0.0;
    msg.radius = static_cast<float>(obj.radius);
    msg.confidence = static_cast<float>(obj.confidence);
    msg.semantic_confidence = static_cast<float>(obj.semantic_confidence);
    msg.covariance = obj.covariance;

    if (obj.has_lidar_stamp) {
      msg.last_lidar_stamp = seconds_to_ros_time(obj.last_lidar_stamp_s);
      msg.lidar_age_s = static_cast<float>(std::max(0.0, now_s - obj.last_lidar_stamp_s));
    } else {
      msg.lidar_age_s = -1.0F;
    }
    if (obj.has_camera_stamp) {
      msg.last_camera_stamp = seconds_to_ros_time(obj.last_camera_stamp_s);
      msg.camera_age_s = static_cast<float>(std::max(0.0, now_s - obj.last_camera_stamp_s));
    } else {
      msg.camera_age_s = -1.0F;
    }
    msg.age = obj.age;
    msg.lidar_hits = obj.lidar_hits;
    msg.camera_hits = obj.camera_hits;
    msg.missed = obj.missed;
    out.objects.push_back(std::move(msg));
  }

  fused_pub_->publish(out);
  if (markers_pub_->get_subscription_count() > 0U) {
    markers_pub_->publish(build_markers(published_objects, stamp));
  }
}

visualization_msgs::msg::MarkerArray SensorFusionNode::build_markers(
  const std::vector<FusedObjectState> & objects,
  const rclcpp::Time & stamp) const
{
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = odom_frame_;
  clear.header.stamp = stamp;
  clear.id = 0;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);

  for (const auto & obj : objects) {
    if (obj.tracking_state == TrackingState::COASTED) {
      continue;
    }

    const bool is_person = obj.class_id == SemanticClass::PERSON;
    visualization_msgs::msg::Marker cyl;
    cyl.header.frame_id = odom_frame_;
    cyl.header.stamp = stamp;
    cyl.ns = "fused_body";
    cyl.id = static_cast<int>(obj.id);
    cyl.type = visualization_msgs::msg::Marker::CYLINDER;
    cyl.action = visualization_msgs::msg::Marker::ADD;
    cyl.pose.position.x = obj.x;
    cyl.pose.position.y = obj.y;
    cyl.pose.position.z = is_person ? 0.85 : 0.22;
    cyl.pose.orientation.w = 1.0;
    cyl.scale.x = 2.0 * obj.radius;
    cyl.scale.y = 2.0 * obj.radius;
    cyl.scale.z = is_person ? 1.70 : 0.44;
    if (is_person) {
      cyl.color.r = (obj.source_mask == (kSourceLidar | kSourceRgbd)) ? 0.10F : 0.35F;
      cyl.color.g = 0.92F;
      cyl.color.b = (obj.source_mask == kSourceRgbd) ? 0.70F : 0.30F;
      cyl.color.a = 0.60F;
    } else if (obj.motion_state == MotionState::DYNAMIC) {
      cyl.color.r = 0.95F;
      cyl.color.g = 0.25F;
      cyl.color.b = 0.20F;
      cyl.color.a = 0.60F;
    } else if (obj.motion_state == MotionState::STATIC) {
      cyl.color.r = 0.20F;
      cyl.color.g = 0.70F;
      cyl.color.b = 0.95F;
      cyl.color.a = 0.45F;
    } else {
      cyl.color.r = 0.95F;
      cyl.color.g = 0.80F;
      cyl.color.b = 0.20F;
      cyl.color.a = 0.50F;
    }
    cyl.lifetime = rclcpp::Duration::from_seconds(0.35);
    array.markers.push_back(cyl);

    const double speed = std::hypot(obj.vx, obj.vy);
    if (obj.motion_state == MotionState::DYNAMIC && speed >= marker_min_arrow_speed_mps_) {
      visualization_msgs::msg::Marker arrow;
      arrow.header.frame_id = odom_frame_;
      arrow.header.stamp = stamp;
      arrow.ns = "fused_velocity";
      arrow.id = static_cast<int>(obj.id);
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point p0;
      p0.x = obj.x;
      p0.y = obj.y;
      p0.z = is_person ? 0.90 : 0.30;
      geometry_msgs::msg::Point p1;
      p1.x = obj.x + obj.vx * marker_velocity_horizon_s_;
      p1.y = obj.y + obj.vy * marker_velocity_horizon_s_;
      p1.z = p0.z;
      arrow.points = {p0, p1};
      arrow.scale.x = 0.04;
      arrow.scale.y = 0.09;
      arrow.scale.z = 0.10;
      arrow.color.r = 1.0F;
      arrow.color.g = is_person ? 0.90F : 0.20F;
      arrow.color.b = 0.15F;
      arrow.color.a = 0.95F;
      arrow.lifetime = rclcpp::Duration::from_seconds(0.35);
      array.markers.push_back(arrow);
    }

    visualization_msgs::msg::Marker text;
    text.header.frame_id = odom_frame_;
    text.header.stamp = stamp;
    text.ns = "fused_label";
    text.id = static_cast<int>(obj.id);
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = obj.x;
    text.pose.position.y = obj.y;
    text.pose.position.z = is_person ? 1.90 : 0.62;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.17;
    text.color.r = 1.0F;
    text.color.g = 1.0F;
    text.color.b = 1.0F;
    text.color.a = 0.95F;

    std::ostringstream ss;
    ss << "#" << obj.id << " " << (is_person ? "PERSON" : "OBJ") << " "
       << motion_label(obj.motion_state);
    if (obj.motion_state == MotionState::DYNAMIC) {
      ss << " " << std::fixed << std::setprecision(2) << speed << "m/s";
    }
    ss << " [";
    if ((obj.source_mask & kSourceLidar) != 0U) {
      ss << "L";
    }
    if ((obj.source_mask & (kSourceLidar | kSourceRgbd)) == (kSourceLidar | kSourceRgbd)) {
      ss << "+";
    }
    if ((obj.source_mask & kSourceRgbd) != 0U) {
      ss << "C";
    }
    if (obj.source_mask == 0U) {
      ss << "-";
    }
    if (is_person) {
      ss << " " << static_cast<int>(std::round(obj.semantic_confidence * 100.0)) << "%";
    }
    ss << "]";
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
  auto node = std::make_shared<dynamuhsim_perception::SensorFusionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
