// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/include/social_mppi_critic/social_prediction_critic.hpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs.
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "dynamuhsim_social_critic/social_cost.hpp"
#include "dynamuhsim_perception_msgs/msg/human_prediction_array.hpp"

// Nav2 (Jazzy) tự thêm tiền tố "mppi::critics::" vào tên critic trong YAML,
// nên class phải nằm trong namespace này.
namespace mppi::critics
{

class SocialPredictionCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

private:
  void onPredictions(const dynamuhsim_perception_msgs::msg::HumanPredictionArray::SharedPtr msg);

  rclcpp::Subscription<dynamuhsim_perception_msgs::msg::HumanPredictionArray>::SharedPtr sub_;
  rclcpp::Clock::SharedPtr clock_;

  std::mutex mtx_;
  std::vector<dynamuhsim_social_critic::Human> humans_;
  std::vector<float> q_;
  float q_dt_{0.4f};
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  std::string pred_frame_;

  dynamuhsim_social_critic::SocialCostModel model_;
  unsigned int power_{1};
  float stale_timeout_{0.6f};
  bool use_conformal_{true};
  std::string topic_;
  rclcpp::Time last_warn_{0, 0, RCL_ROS_TIME};
};

}  // namespace mppi::critics
