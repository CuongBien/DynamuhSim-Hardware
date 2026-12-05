/**
 * @file rgbd_obstacle_cloud_node.cpp
 * @brief E08.2A RGB-D PointCloud2 filtering pipeline for Nav2 VoxelLayer.
 *
 * Converts D435i PointCloud2 into two lightweight clouds in `base_footprint`:
 *   1) `/camera/obstacles_cloud`: voxelized, self-filtered, RANSAC ground-removed,
 *      and radius-denoised obstacle points for VoxelLayer marking.
 *   2) `/camera/clearing_cloud`: voxelized, self-filtered points (including floor
 *      and background) for VoxelLayer raytrace clearing without phantom floor marks.
 */

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pcl/ModelCoefficients.h>
#include <pcl/common/common.h>
#include <pcl/filters/passthrough.h>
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
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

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

    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    obstacles_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(obstacles_topic_, pub_qos);
    clearing_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(clearing_topic_, pub_qos);

    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&RgbdObstacleCloudNode::onCloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "RGB-D obstacle filter ready: %s -> %s (clear=%s), frame=%s, range=[%.2f, %.2f]m, "
      "z=[%.3f, %.2f]m, leaf=%.3fm",
      input_topic_.c_str(), obstacles_topic_.c_str(), clearing_topic_.c_str(),
      target_frame_.c_str(), min_range_m_, max_range_m_,
      ground_clearance_m_, max_obstacle_height_m_, voxel_leaf_m_);
  }

private:
  void declareAndLoadParams()
  {
    input_topic_ = this->declare_parameter<std::string>("input_topic", "/camera/camera/depth/color/points");
    obstacles_topic_ = this->declare_parameter<std::string>("obstacles_topic", "/camera/obstacles_cloud");
    clearing_topic_ = this->declare_parameter<std::string>("clearing_topic", "/camera/clearing_cloud");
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

    max_obstacle_height_m_ = this->declare_parameter<double>("max_obstacle_height_m", 0.50);
    clearing_min_z_ = this->declare_parameter<double>("clearing_min_z", -0.10);
    clearing_max_z_ = this->declare_parameter<double>("clearing_max_z", 2.80);

    outlier_radius_m_ = this->declare_parameter<double>("outlier_radius_m", 0.07);
    outlier_min_neighbors_ = this->declare_parameter<int>("outlier_min_neighbors", 3);
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    const rclcpp::Time stamp(msg->header.stamp);
    if (max_rate_hz_ > 0.0 && last_processed_stamp_.nanoseconds() > 0) {
      const double dt = (stamp - last_processed_stamp_).seconds();
      if (dt >= 0.0 && dt < (0.85 / max_rate_hz_)) {
        return;
      }
    }

    CloudPtr raw(new CloudT());
    pcl::fromROSMsg(*msg, *raw);
    if (raw->empty()) {
      return;
    }

    CloudPtr obs_sensor = filterSensorRangeAndVoxel(raw, min_range_m_, max_range_m_, voxel_leaf_m_);
    CloudPtr clr_sensor = filterSensorRangeAndVoxel(raw, min_range_m_, clearing_max_range_m_, clearing_voxel_leaf_m_);

    CloudPtr obs_base(new CloudT());
    CloudPtr clr_base(new CloudT());
    if (!transformToTarget(obs_sensor, msg->header, obs_base) ||
        !transformToTarget(clr_sensor, msg->header, clr_base))
    {
      return;
    }
    last_processed_stamp_ = stamp;

    CloudPtr bounded(new CloudT());
    CloudPtr clearing(new CloudT());
    filterSelfAndBounds(obs_base, ground_candidate_min_z_, max_obstacle_height_m_, bounded);
    filterSelfAndBounds(clr_base, clearing_min_z_, clearing_max_z_, clearing);

    CloudPtr obstacles = removeGroundAndNoise(bounded);

    publishCloud(*obstacles_pub_, *obstacles, msg->header.stamp);
    publishCloud(*clearing_pub_, *clearing, msg->header.stamp);
  }

  CloudPtr filterSensorRangeAndVoxel(
    const CloudPtr & in, double z_min, double z_max, double leaf_m) const
  {
    CloudPtr pass(new CloudT());
    pcl::PassThrough<PointT> pt;
    pt.setInputCloud(in);
    pt.setFilterFieldName("z");
    pt.setFilterLimits(static_cast<float>(z_min), static_cast<float>(z_max));
    pt.filter(*pass);
    return voxelize(pass, leaf_m);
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
    const CloudPtr & in, const std_msgs::msg::Header & hdr, CloudPtr & out)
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
      if (tf_buffer_.canTransform(
          target_frame_, hdr.frame_id, tf2_ros::fromMsg(hdr.stamp),
          tf2::durationFromSec(tf_timeout_sec_)))
      {
        tf = tf_buffer_.lookupTransform(target_frame_, hdr.frame_id, tf2_ros::fromMsg(hdr.stamp));
      } else {
        tf = tf_buffer_.lookupTransform(target_frame_, hdr.frame_id, tf2::TimePointZero);
      }
      pcl_ros::transformPointCloud(*in, *out, tf);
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

  CloudPtr removeGroundAndNoise(const CloudPtr & bounded) const
  {
    CloudPtr non_ground(new CloudT());
    if (bounded->empty()) {
      return non_ground;
    }
    non_ground->reserve(bounded->size());

    float a = 0.0f, b = 0.0f, c = 1.0f, d = 0.0f;
    const bool has_plane = fitGroundPlane(bounded, a, b, c, d);
    const float clearance = static_cast<float>(ground_clearance_m_);
    const float fallback_z = static_cast<float>(fallback_ground_z_);

    const float min_abs_z = static_cast<float>(min_abs_z_m_);
    for (const auto & p : bounded->points) {
      if (p.z < min_abs_z) {
        continue;
      }
      const float height = has_plane ? (a * p.x + b * p.y + c * p.z + d) : p.z;
      const float thresh = has_plane ? clearance : fallback_z;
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

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacles_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_pub_;
  rclcpp::Time last_processed_stamp_{0, 0, RCL_ROS_TIME};

  std::string input_topic_;
  std::string obstacles_topic_;
  std::string clearing_topic_;
  std::string target_frame_;
  double max_rate_hz_{10.0};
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
  double max_obstacle_height_m_{0.50};
  double clearing_min_z_{-0.10};
  double clearing_max_z_{2.80};
  double outlier_radius_m_{0.07};
  int outlier_min_neighbors_{3};
};

}  // namespace dynamuhsim_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dynamuhsim_navigation::RgbdObstacleCloudNode>());
  rclcpp::shutdown();
  return 0;
}
