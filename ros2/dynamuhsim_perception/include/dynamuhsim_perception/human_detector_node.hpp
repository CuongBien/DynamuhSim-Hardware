#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "dynamuhsim_perception/human_localizer.hpp"
#include "dynamuhsim_perception/yolo_trt_engine.hpp"
#include "dynamuhsim_perception_msgs/msg/human_detection_array.hpp"

namespace dynamuhsim_perception
{

class HumanDetectorNode final : public rclcpp::Node
{
public:
  explicit HumanDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~HumanDetectorNode() override;

private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image,
    sensor_msgs::msg::Image,
    sensor_msgs::msg::CameraInfo>;

  struct PendingFrame
  {
    rclcpp::Time stamp;
    std::string camera_frame_id;
    // Keep the ROS buffers alive while read-only Mat views are used on the worker.
    sensor_msgs::msg::Image::ConstSharedPtr color_msg;
    sensor_msgs::msg::Image::ConstSharedPtr depth_msg;
    cv::Mat rgb;
    cv::Mat depth;
    CameraIntrinsics intrinsics;
  };

  void on_synced_frames(
    const sensor_msgs::msg::Image::ConstSharedPtr & color_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr & depth_msg,
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info_msg);

  void worker_loop();
  void process_frame(PendingFrame && frame);

  visualization_msgs::msg::MarkerArray build_markers(
    const dynamuhsim_perception_msgs::msg::HumanDetectionArray & msg) const;

  sensor_msgs::msg::Image::SharedPtr build_debug_image(
    const PendingFrame & frame,
    const std::vector<LocalizedHuman> & humans,
    double inference_ms) const;

  std::string color_topic_;
  std::string depth_topic_;
  std::string camera_info_topic_;
  std::string odom_frame_;
  std::string detections_topic_;
  std::string markers_topic_;
  std::string debug_image_topic_;
  std::string class_label_{"person"};
  double tf_timeout_s_{0.06};
  bool always_publish_debug_image_{false};
  bool use_reliable_camera_qos_{true};
  bool auto_enable_align_depth_{true};
  std::string camera_param_node_{"/camera/camera"};
  DepthLocalizationConfig depth_cfg_;

  std::unique_ptr<YoloTrtEngine> engine_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  message_filters::Subscriber<sensor_msgs::msg::Image> color_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> depth_sub_;
  message_filters::Subscriber<sensor_msgs::msg::CameraInfo> info_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  rclcpp::Publisher<dynamuhsim_perception_msgs::msg::HumanDetectionArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;
  rclcpp::AsyncParametersClient::SharedPtr camera_param_client_;
  rclcpp::TimerBase::SharedPtr align_check_timer_;
  std::atomic<bool> received_synced_frame_{false};
  bool align_enable_requested_{false};
  int align_check_attempts_{0};

  void check_and_enable_align_depth();

  std::mutex frame_mutex_;
  std::condition_variable frame_cv_;
  std::optional<PendingFrame> pending_frame_;
  std::uint64_t overwritten_frames_{0U};
  bool stop_requested_{false};
  std::thread worker_thread_;
};

}  // namespace dynamuhsim_perception
