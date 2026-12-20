#include "dynamuhsim_perception/human_detector_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace dynamuhsim_perception
{
namespace
{

std::string expand_user_path(const std::string & path)
{
  if (path.size() >= 2U && path[0] == '~' && path[1] == '/') {
    const char * home = std::getenv("HOME");
    if (home != nullptr) {
      return std::string(home) + path.substr(1U);
    }
  }
  return path;
}

cv::Mat image_msg_to_rgb_mat(const sensor_msgs::msg::Image & msg)
{
  const int rows = static_cast<int>(msg.height);
  const int cols = static_cast<int>(msg.width);
  if (rows <= 0 || cols <= 0 || msg.step < msg.width * 3U ||
      msg.data.size() < static_cast<std::size_t>(msg.height) * msg.step)
  {
    throw std::runtime_error("Invalid RGB image buffer size");
  }
  const cv::Mat view(rows, cols, CV_8UC3, const_cast<std::uint8_t *>(msg.data.data()), msg.step);
  if (msg.encoding == sensor_msgs::image_encodings::RGB8) {
    return view;
  }
  if (msg.encoding == sensor_msgs::image_encodings::BGR8) {
    cv::Mat rgb;
    cv::cvtColor(view, rgb, cv::COLOR_BGR2RGB);
    return rgb;
  }
  throw std::runtime_error("Unsupported color encoding: " + msg.encoding);
}

cv::Mat image_msg_to_depth_mat(const sensor_msgs::msg::Image & msg)
{
  const int rows = static_cast<int>(msg.height);
  const int cols = static_cast<int>(msg.width);
  if (rows <= 0 || cols <= 0) {
    throw std::runtime_error("Invalid depth image dimensions");
  }
  if (msg.encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
      msg.encoding == sensor_msgs::image_encodings::MONO16)
  {
    if (msg.step < msg.width * 2U ||
        msg.data.size() < static_cast<std::size_t>(msg.height) * msg.step)
    {
      throw std::runtime_error("Invalid 16UC1 depth buffer size");
    }
    return cv::Mat(
      rows, cols, CV_16UC1, const_cast<std::uint8_t *>(msg.data.data()), msg.step);
  }
  if (msg.encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
    if (msg.step < msg.width * 4U ||
        msg.data.size() < static_cast<std::size_t>(msg.height) * msg.step)
    {
      throw std::runtime_error("Invalid 32FC1 depth buffer size");
    }
    return cv::Mat(
      rows, cols, CV_32FC1, const_cast<std::uint8_t *>(msg.data.data()), msg.step);
  }
  throw std::runtime_error("Unsupported depth encoding: " + msg.encoding);
}

}  // namespace

HumanDetectorNode::HumanDetectorNode(const rclcpp::NodeOptions & options)
: Node("human_detector_node", options)
{
  cv::setNumThreads(1);
  color_topic_ = declare_parameter<std::string>(
    "color_topic", "/camera/camera/color/image_raw");
  depth_topic_ = declare_parameter<std::string>(
    "depth_topic", "/camera/camera/aligned_depth_to_color/image_raw");
  camera_info_topic_ = declare_parameter<std::string>(
    "camera_info_topic", "/camera/camera/color/camera_info");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  detections_topic_ = declare_parameter<std::string>(
    "detections_topic", "/perception/human_detections");
  markers_topic_ = declare_parameter<std::string>(
    "markers_topic", "/perception/human_markers");
  debug_image_topic_ = declare_parameter<std::string>(
    "debug_image_topic", "/perception/human_debug_image");
  class_label_ = declare_parameter<std::string>("class_label", "person");
  tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.06);
  always_publish_debug_image_ = declare_parameter<bool>(
    "always_publish_debug_image", false);
  use_reliable_camera_qos_ = declare_parameter<bool>(
    "use_reliable_camera_qos", true);
  auto_enable_align_depth_ = declare_parameter<bool>(
    "auto_enable_align_depth", true);
  camera_param_node_ = declare_parameter<std::string>(
    "camera_param_node", "/camera/camera");

  YoloTrtEngine::Config trt_cfg;
  trt_cfg.engine_path = expand_user_path(declare_parameter<std::string>(
    "engine_path", "~/.dynamuhsim/models/yolo26n_fp16.engine"));
  trt_cfg.target_class_id = declare_parameter<int>("target_class_id", 0);
  trt_cfg.conf_threshold = static_cast<float>(declare_parameter<double>("conf_threshold", 0.45));
  trt_cfg.nms_iou_threshold = static_cast<float>(
    declare_parameter<double>("nms_iou_threshold", 0.45));

  depth_cfg_.roi_width_ratio = declare_parameter<double>("depth.roi_width_ratio", 0.45);
  depth_cfg_.roi_y_start_ratio = declare_parameter<double>("depth.roi_y_start_ratio", 0.18);
  depth_cfg_.roi_y_end_ratio = declare_parameter<double>("depth.roi_y_end_ratio", 0.68);
  depth_cfg_.sample_stride_px = declare_parameter<int>("depth.sample_stride_px", 2);
  depth_cfg_.depth_scale_16u_to_m = declare_parameter<double>(
    "depth.depth_scale_16u_to_m", 0.001);
  depth_cfg_.min_depth_m = declare_parameter<double>("depth.min_depth_m", 0.25);
  depth_cfg_.max_depth_m = declare_parameter<double>("depth.max_depth_m", 8.0);
  depth_cfg_.foreground_quantile = declare_parameter<double>(
    "depth.foreground_quantile", 0.20);
  depth_cfg_.foreground_band_m = declare_parameter<double>("depth.foreground_band_m", 0.45);
  depth_cfg_.mad_sigma_scale = declare_parameter<double>("depth.mad_sigma_scale", 2.5);
  depth_cfg_.min_band_half_width_m = declare_parameter<double>(
    "depth.min_band_half_width_m", 0.15);
  depth_cfg_.min_valid_samples = static_cast<std::size_t>(
    std::max(1, static_cast<int>(declare_parameter<int>("depth.min_valid_samples", 12))));

  engine_ = std::make_unique<YoloTrtEngine>(trt_cfg);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  detections_pub_ = create_publisher<dynamuhsim_perception_msgs::msg::HumanDetectionArray>(
    detections_topic_, 10);
  markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    markers_topic_, rclcpp::QoS(5).reliable());
  debug_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
    debug_image_topic_, rclcpp::QoS(2).reliable());

  auto camera_qos = use_reliable_camera_qos_ ? rmw_qos_profile_default : rmw_qos_profile_sensor_data;
  camera_qos.depth = 5;
  color_sub_.subscribe(this, color_topic_, camera_qos);
  depth_sub_.subscribe(this, depth_topic_, camera_qos);
  info_sub_.subscribe(this, camera_info_topic_, camera_qos);

  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(5), color_sub_, depth_sub_, info_sub_);
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.04));
  sync_->registerCallback(std::bind(
    &HumanDetectorNode::on_synced_frames, this,
    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  if (auto_enable_align_depth_ && !camera_param_node_.empty()) {
    camera_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      this, camera_param_node_);
    align_check_timer_ = create_wall_timer(
      std::chrono::seconds(2),
      std::bind(&HumanDetectorNode::check_and_enable_align_depth, this));
  }

  worker_thread_ = std::thread(&HumanDetectorNode::worker_loop, this);

  RCLCPP_INFO(
    get_logger(),
    "HumanDetectorNode ready: CUDA RGB -> TensorRT graph, engine=%s (%dx%d) rgb=%s depth=%s -> %s",
    trt_cfg.engine_path.c_str(), engine_->input_width(), engine_->input_height(),
    color_topic_.c_str(), depth_topic_.c_str(), detections_topic_.c_str());
}

HumanDetectorNode::~HumanDetectorNode()
{
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    stop_requested_ = true;
  }
  frame_cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

void HumanDetectorNode::on_synced_frames(
  const sensor_msgs::msg::Image::ConstSharedPtr & color_msg,
  const sensor_msgs::msg::Image::ConstSharedPtr & depth_msg,
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info_msg)
{
  // Aligned depth must use RGB pixels and the same optical frame. Refuse a
  // raw depth stream accidentally mapped to the aligned topic.
  if (color_msg->header.frame_id.empty() ||
      color_msg->header.frame_id != depth_msg->header.frame_id ||
      color_msg->header.frame_id != info_msg->header.frame_id ||
      color_msg->width != depth_msg->width || color_msg->height != depth_msg->height ||
      color_msg->width != info_msg->width || color_msg->height != info_msg->height ||
      depth_msg->is_bigendian)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "Expected aligned little-endian depth and matching color CameraInfo");
    return;
  }
  received_synced_frame_.store(true);
  CameraIntrinsics intrinsics{
    info_msg->k[0], info_msg->k[4], info_msg->k[2], info_msg->k[5]};
  if (!intrinsics.valid()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000, "CameraInfo intrinsics are invalid (fx/fy <= 0)");
    return;
  }

  cv::Mat rgb;
  cv::Mat depth;
  try {
    rgb = image_msg_to_rgb_mat(*color_msg);
    depth = image_msg_to_depth_mat(*depth_msg);
  } catch (const std::exception & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000, "Image conversion failed: %s", ex.what());
    return;
  }

  PendingFrame next;
  next.stamp = rclcpp::Time(color_msg->header.stamp);
  next.camera_frame_id = color_msg->header.frame_id;
  next.color_msg = color_msg;
  next.depth_msg = depth_msg;
  next.rgb = std::move(rgb);
  next.depth = std::move(depth);
  next.intrinsics = intrinsics;

  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (pending_frame_.has_value()) {
      ++overwritten_frames_;
    }
    pending_frame_ = std::move(next);
  }
  frame_cv_.notify_one();
}

void HumanDetectorNode::check_and_enable_align_depth()
{
  if (received_synced_frame_.load() || align_enable_requested_ || !camera_param_client_) {
    if (align_check_timer_) {
      align_check_timer_->cancel();
    }
    return;
  }
  ++align_check_attempts_;
  if (!camera_param_client_->service_is_ready()) {
    if (align_check_attempts_ >= 10 && align_check_timer_) {
      align_check_timer_->cancel();
    }
    return;
  }
  align_enable_requested_ = true;
  if (align_check_timer_) {
    align_check_timer_->cancel();
  }
  RCLCPP_INFO(
    get_logger(),
    "No aligned depth frames yet; requesting align_depth.enable=true on %s",
    camera_param_node_.c_str());
  camera_param_client_->set_parameters(
    {rclcpp::Parameter("align_depth.enable", true)},
    [this](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
      try {
        const auto results = future.get();
        if (!results.empty() && results[0].successful) {
          RCLCPP_INFO(get_logger(), "Enabled align_depth.enable=true on %s", camera_param_node_.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "Camera rejected align_depth.enable=true");
        }
      } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "Failed setting align_depth.enable: %s", ex.what());
      }
    });
}

void HumanDetectorNode::worker_loop()
{
  while (true) {
    PendingFrame frame;
    {
      std::unique_lock<std::mutex> lock(frame_mutex_);
      frame_cv_.wait(lock, [this]() {
        return stop_requested_ || pending_frame_.has_value();
      });
      if (stop_requested_) {
        return;
      }
      frame = std::move(*pending_frame_);
      pending_frame_.reset();
    }
    process_frame(std::move(frame));
  }
}

void HumanDetectorNode::process_frame(PendingFrame && frame)
{
  const auto t_start = std::chrono::steady_clock::now();
  std::vector<RawBboxDetection> raw_dets;
  try {
    raw_dets = engine_->infer(frame.rgb);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000, "TensorRT inference failed: %s", ex.what());
    return;
  }
  const auto t_infer = std::chrono::steady_clock::now();
  const auto humans = localize_humans_rgbd(
    frame.depth, raw_dets, frame.intrinsics, depth_cfg_);

  dynamuhsim_perception_msgs::msg::HumanDetectionArray out_msg;
  out_msg.header.stamp = frame.stamp;
  out_msg.header.frame_id = odom_frame_;
  out_msg.camera_frame_id = frame.camera_frame_id;
  out_msg.detections.reserve(humans.size());

  // All people share one exposure. Bound the TF wait once per frame.
  std::optional<geometry_msgs::msg::TransformStamped> to_odom;
  if (std::any_of(humans.begin(), humans.end(), [](const auto & h) {return h.has_depth;})) {
    try {
      to_odom = tf_buffer_->lookupTransform(
        odom_frame_, frame.camera_frame_id, frame.stamp,
        rclcpp::Duration::from_seconds(std::max(0.0, tf_timeout_s_)));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "TF %s -> %s unavailable at stamp: %s",
        frame.camera_frame_id.c_str(), odom_frame_.c_str(), ex.what());
    }
  }
  for (const auto & h : humans) {
    dynamuhsim_perception_msgs::msg::HumanDetection det_msg;
    det_msg.class_name = class_label_;
    det_msg.class_id = h.bbox.class_id;
    det_msg.confidence = h.bbox.confidence;
    det_msg.bbox_xmin = h.bbox.xmin;
    det_msg.bbox_ymin = h.bbox.ymin;
    det_msg.bbox_xmax = h.bbox.xmax;
    det_msg.bbox_ymax = h.bbox.ymax;
    det_msg.position_camera.x = h.position_camera.x;
    det_msg.position_camera.y = h.position_camera.y;
    det_msg.position_camera.z = h.position_camera.z;
    det_msg.depth_m = static_cast<float>(h.depth_m);
    det_msg.valid_depth_samples = static_cast<std::uint32_t>(h.valid_depth_samples);
    det_msg.has_odom_pose = false;

    if (h.has_depth && to_odom) {
      tf2::doTransform(det_msg.position_camera, det_msg.position_odom, *to_odom);
      det_msg.has_odom_pose = true;
    }
    out_msg.detections.push_back(det_msg);
  }

  const auto t_end = std::chrono::steady_clock::now();
  const float infer_ms = std::chrono::duration<float, std::milli>(t_infer - t_start).count();
  out_msg.inference_time_ms = infer_ms;
  out_msg.processing_time_ms = std::chrono::duration<float, std::milli>(t_end - t_start).count();

  detections_pub_->publish(out_msg);
  if (markers_pub_->get_subscription_count() > 0U) {
    markers_pub_->publish(build_markers(out_msg));
  }
  if (always_publish_debug_image_ || debug_image_pub_->get_subscription_count() > 0U) {
    debug_image_pub_->publish(*build_debug_image(frame, humans, infer_ms));
  }
}

visualization_msgs::msg::MarkerArray HumanDetectorNode::build_markers(
  const dynamuhsim_perception_msgs::msg::HumanDetectionArray & msg) const
{
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = odom_frame_;
  clear.header.stamp = msg.header.stamp;
  clear.id = 0;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);

  for (std::size_t i = 0; i < msg.detections.size(); ++i) {
    const auto & det = msg.detections[i];
    if (!det.has_odom_pose) {
      continue;
    }

    visualization_msgs::msg::Marker body;
    body.header.frame_id = odom_frame_;
    body.header.stamp = msg.header.stamp;
    body.ns = "human_body";
    body.id = static_cast<int>(i);
    body.type = visualization_msgs::msg::Marker::CYLINDER;
    body.action = visualization_msgs::msg::Marker::ADD;
    body.pose.position.x = det.position_odom.x;
    body.pose.position.y = det.position_odom.y;
    body.pose.position.z = 0.85;
    body.pose.orientation.w = 1.0;
    body.scale.x = 0.45;
    body.scale.y = 0.45;
    body.scale.z = 1.70;
    body.color.r = 0.15f;
    body.color.g = 0.95f;
    body.color.b = 0.40f;
    body.color.a = 0.55f;
    body.lifetime = rclcpp::Duration::from_seconds(0.35);
    array.markers.push_back(body);

    visualization_msgs::msg::Marker label;
    label.header.frame_id = odom_frame_;
    label.header.stamp = msg.header.stamp;
    label.ns = "human_label";
    label.id = static_cast<int>(i);
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.position.x = det.position_odom.x;
    label.pose.position.y = det.position_odom.y;
    label.pose.position.z = 1.90;
    label.pose.orientation.w = 1.0;
    label.scale.z = 0.18;
    label.color.r = 0.25f;
    label.color.g = 1.0f;
    label.color.b = 0.50f;
    label.color.a = 0.95f;
    std::ostringstream ss;
    ss << "Human #" << (i + 1U) << " " << std::fixed << std::setprecision(2)
       << det.depth_m << "m (" << static_cast<int>(std::round(det.confidence * 100.0f)) << "%)";
    label.text = ss.str();
    label.lifetime = rclcpp::Duration::from_seconds(0.35);
    array.markers.push_back(label);
  }
  return array;
}

sensor_msgs::msg::Image::SharedPtr HumanDetectorNode::build_debug_image(
  const PendingFrame & frame,
  const std::vector<LocalizedHuman> & humans,
  double inference_ms) const
{
  cv::Mat canvas = frame.rgb.clone();
  for (const auto & h : humans) {
    const cv::Point p1(
      std::clamp(static_cast<int>(std::round(h.bbox.xmin)), 0, canvas.cols - 1),
      std::clamp(static_cast<int>(std::round(h.bbox.ymin)), 0, canvas.rows - 1));
    const cv::Point p2(
      std::clamp(static_cast<int>(std::round(h.bbox.xmax)), 0, canvas.cols - 1),
      std::clamp(static_cast<int>(std::round(h.bbox.ymax)), 0, canvas.rows - 1));
    const cv::Scalar box_color = h.has_depth ? cv::Scalar(40, 235, 110) : cv::Scalar(245, 185, 30);
    cv::rectangle(canvas, p1, p2, box_color, 2);

    // Show inner torso ROI used for robust depth sampling.
    const float bw = h.bbox.xmax - h.bbox.xmin;
    const float bh = h.bbox.ymax - h.bbox.ymin;
    const float mx = 0.5F * (1.0F - static_cast<float>(depth_cfg_.roi_width_ratio)) * bw;
    const cv::Point r1(
      std::clamp(static_cast<int>(std::round(h.bbox.xmin + mx)), 0, canvas.cols - 1),
      std::clamp(static_cast<int>(std::round(
        h.bbox.ymin + static_cast<float>(depth_cfg_.roi_y_start_ratio) * bh)), 0, canvas.rows - 1));
    const cv::Point r2(
      std::clamp(static_cast<int>(std::round(h.bbox.xmax - mx)), 0, canvas.cols - 1),
      std::clamp(static_cast<int>(std::round(
        h.bbox.ymin + static_cast<float>(depth_cfg_.roi_y_end_ratio) * bh)), 0, canvas.rows - 1));
    cv::rectangle(canvas, r1, r2, cv::Scalar(60, 200, 255), 1);

    std::ostringstream ss;
    ss << class_label_ << " " << static_cast<int>(std::round(h.bbox.confidence * 100.0F)) << "%";
    if (h.has_depth) {
      ss << " " << std::fixed << std::setprecision(2) << h.depth_m << "m";
    } else {
      ss << " no-depth";
    }
    const int text_y = std::max(18, p1.y - 6);
    cv::putText(
      canvas, ss.str(), cv::Point(p1.x, text_y),
      cv::FONT_HERSHEY_SIMPLEX, 0.52, box_color, 2);
  }

  std::ostringstream hud;
  hud << "YOLO26n TRT FP16: " << std::fixed << std::setprecision(1) << inference_ms << " ms";
  cv::putText(
    canvas, hud.str(), cv::Point(10, 22),
    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255), 2);

  auto out = std::make_shared<sensor_msgs::msg::Image>();
  out->header.stamp = frame.stamp;
  out->header.frame_id = frame.camera_frame_id;
  out->height = static_cast<std::uint32_t>(canvas.rows);
  out->width = static_cast<std::uint32_t>(canvas.cols);
  out->encoding = sensor_msgs::image_encodings::RGB8;
  out->is_bigendian = 0U;
  out->step = static_cast<std::uint32_t>(canvas.cols * 3);
  out->data.resize(static_cast<std::size_t>(out->height) * out->step);
  if (canvas.isContinuous()) {
    std::memcpy(out->data.data(), canvas.data, out->data.size());
  } else {
    for (int r = 0; r < canvas.rows; ++r) {
      std::memcpy(
        out->data.data() + static_cast<std::size_t>(r) * out->step,
        canvas.ptr<std::uint8_t>(r), out->step);
    }
  }
  return out;
}

}  // namespace dynamuhsim_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<dynamuhsim_perception::HumanDetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
