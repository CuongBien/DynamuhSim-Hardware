#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "dynamuhsim_perception/sensor_fusion.hpp"
#include "dynamuhsim_perception_msgs/msg/fused_object_array.hpp"
#include "dynamuhsim_perception_msgs/msg/human_detection_array.hpp"
#include "dynamuhsim_perception_msgs/msg/tracked_object_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace dynamuhsim_perception
{

class SensorFusionNode final : public rclcpp::Node
{
public:
  explicit SensorFusionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

private:
  struct QueuedEvent
  {
    enum class Kind
    {
      LIDAR,
      CAMERA,
    };

    Kind kind{Kind::LIDAR};
    double stamp_s{0.0};
    std::chrono::steady_clock::time_point received;
    dynamuhsim_perception_msgs::msg::TrackedObjectArray::ConstSharedPtr lidar_msg;
    dynamuhsim_perception_msgs::msg::HumanDetectionArray::ConstSharedPtr camera_msg;
  };

  void on_lidar_tracks(
    dynamuhsim_perception_msgs::msg::TrackedObjectArray::ConstSharedPtr msg);
  void on_human_detections(
    dynamuhsim_perception_msgs::msg::HumanDetectionArray::ConstSharedPtr msg);
  void flush_queue();

  std::optional<CameraFov2D> lookup_camera_fov(
    const std::string & camera_frame,
    const rclcpp::Time & stamp) const;

  void publish_fused(
    const std::vector<FusedObjectState> & objects,
    const rclcpp::Time & stamp,
    float processing_ms);

  visualization_msgs::msg::MarkerArray build_markers(
    const std::vector<FusedObjectState> & objects,
    const rclcpp::Time & stamp) const;

  std::string tracked_objects_topic_;
  std::string human_detections_topic_;
  std::string fused_objects_topic_;
  std::string fused_markers_topic_;
  std::string odom_frame_;

  double reorder_delay_s_{0.035};
  double camera_horizontal_fov_rad_{1.15};
  double tf_timeout_s_{0.02};
  double marker_velocity_horizon_s_{1.0};
  double marker_min_arrow_speed_mps_{0.12};
  bool publish_tentative_{false};

  SensorFusion fusion_;
  std::vector<QueuedEvent> queue_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<dynamuhsim_perception_msgs::msg::TrackedObjectArray>::SharedPtr lidar_sub_;
  rclcpp::Subscription<dynamuhsim_perception_msgs::msg::HumanDetectionArray>::SharedPtr camera_sub_;
  rclcpp::Publisher<dynamuhsim_perception_msgs::msg::FusedObjectArray>::SharedPtr fused_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
};

}  // namespace dynamuhsim_perception
