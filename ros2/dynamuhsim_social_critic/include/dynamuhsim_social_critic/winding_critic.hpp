// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/include/social_mppi_critic/winding_critic.hpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs.
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "dynamuhsim_social_critic/winding_cost.hpp"
#include "dynamuhsim_perception_msgs/msg/human_prediction_array.hpp"
#include "dynamuhsim_perception_msgs/msg/human_track_array.hpp"

namespace mppi::critics
{

// Critic topo "Winding Through" (Mavrogiannis et al., RA-L 2023), chạy SONG SONG với
// SocialPredictionCritic (critic đó lo va chạm + vùng cá nhân, critic này chỉ lo phía vượt).
// Đọc /social/predictions (vị trí tương lai, id) và tùy chọn /social/tracks (yaw thân từ leg_pose_tracker).
class WindingCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

private:
  void onPredictions(const dynamuhsim_perception_msgs::msg::HumanPredictionArray::SharedPtr msg);
  void onTracks(const dynamuhsim_perception_msgs::msg::HumanTrackArray::SharedPtr msg);

  rclcpp::Subscription<dynamuhsim_perception_msgs::msg::HumanPredictionArray>::SharedPtr pred_sub_;
  rclcpp::Subscription<dynamuhsim_perception_msgs::msg::HumanTrackArray>::SharedPtr track_sub_;
  rclcpp::Clock::SharedPtr clock_;

  struct Yaw
  {
    float yaw{0.0f};
    float yaw_std{1.0f};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  };

  std::mutex mtx_;
  std::vector<dynamuhsim_social_critic::WindingHuman> humans_;
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  std::string pred_frame_;
  std::unordered_map<uint32_t, Yaw> yaws_;
  std::string track_frame_;

  dynamuhsim_social_critic::WindingCostModel model_;
  float weight_{1.0f};
  float stale_timeout_{0.6f};
  float yaw_max_age_{0.5f};
  bool use_yaw_{true};
  std::string pred_topic_, track_topic_;
  rclcpp::Time last_warn_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_log_{0, 0, RCL_ROS_TIME};
};

}  // namespace mppi::critics
