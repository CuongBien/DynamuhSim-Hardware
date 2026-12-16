#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <optional>
#include <string>

#include "dynamuhsim_perception/local_occupancy_grid.hpp"
#include "dynamuhsim_perception/object_detector.hpp"
#include "dynamuhsim_perception/object_tracker.hpp"
#include "dynamuhsim_perception/scan_processor.hpp"
#include "dynamuhsim_perception_msgs/msg/tracked_object_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace dynamuhsim_perception
{

class DynamicPerceptionNode : public rclcpp::Node
{
public:
  explicit DynamicPerceptionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

private:
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void process_pending_scan();
  bool process_scan(const sensor_msgs::msg::LaserScan & msg);
  std::optional<Pose2D> lookup_pose(
    const std::string & target_frame,
    const std::string & source_frame,
    const rclcpp::Time & stamp) const;
  visualization_msgs::msg::MarkerArray build_markers(
    const std::vector<TrackedObjectState> & tracks,
    const rclcpp::Time & stamp) const;

  std::string scan_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string laser_frame_override_;
  std::string tracked_objects_topic_;
  std::string markers_topic_;

  std::uint32_t min_publish_hits_{2};
  double max_tf_wait_s_{0.28};
  double marker_velocity_horizon_s_{1.0};
  double marker_min_arrow_speed_mps_{0.12};
  bool use_free_space_filter_{true};

  ScanProcessor scan_processor_;
  ObjectDetector object_detector_;
  LocalOccupancyGrid local_grid_;
  ObjectTracker object_tracker_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::TimerBase::SharedPtr scan_timer_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<dynamuhsim_perception_msgs::msg::TrackedObjectArray>::SharedPtr objects_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;

  struct PendingScan
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr message;
    std::chrono::steady_clock::time_point received;
  };
  std::deque<PendingScan> pending_scans_;
  rclcpp::Time newest_scan_stamp_{0, 0, RCL_ROS_TIME};
  std::size_t dropped_scans_{0};

  std::optional<Pose2D> cached_base_to_laser_;
  std::string cached_laser_frame_;
};

}  // namespace dynamuhsim_perception
