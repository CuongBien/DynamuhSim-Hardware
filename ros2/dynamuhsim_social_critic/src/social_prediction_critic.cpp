// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/src/social_prediction_critic.cpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs.
#include "dynamuhsim_social_critic/social_prediction_critic.hpp"

#include <cmath>
#include <utility>

namespace mppi::critics
{

void SocialPredictionCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  dynamuhsim_social_critic::SocialCostParams p;
  getParam(power_, "cost_power", 1);
  getParam(p.weight, "cost_weight", 10.0f);
  getParam(p.collision_cost, "collision_cost", 50.0f);
  getParam(p.collision_distance, "collision_distance", 0.525f);
  getParam(p.min_mode_weight, "min_mode_weight", 0.1f);
  getParam(p.sigma_front, "sigma_front", 0.6f);
  getParam(p.sigma_front_speed_gain, "sigma_front_speed_gain", 0.5f);
  getParam(p.sigma_rear, "sigma_rear", 0.45f);
  getParam(p.sigma_side, "sigma_side", 0.45f);
  getParam(p.discount, "discount", 0.98f);
  getParam(p.no_discount_time, "no_discount_time", 1.5f);
  getParam(p.active_radius, "active_radius", 5.0f);
  getParam(p.max_conformal_radius, "max_conformal_radius", 1.0f);
  getParam(p.cutoff_distance, "cutoff_distance", 3.0f);
  getParam(stale_timeout_, "stale_timeout", 0.6f);
  getParam(use_conformal_, "use_conformal", true);
  getParam(topic_, "topic", std::string("/social/predictions"));
  model_.setParams(p);

  auto node = parent_.lock();
  clock_ = node->get_clock();
  sub_ = node->create_subscription<dynamuhsim_perception_msgs::msg::HumanPredictionArray>(
    topic_, rclcpp::SensorDataQoS(),
    std::bind(&SocialPredictionCritic::onPredictions, this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_, "SocialPredictionCritic: topic=%s weight=%.2f collision_distance=%.3f conformal=%s",
    topic_.c_str(), p.weight, p.collision_distance, use_conformal_ ? "on" : "off");
}

void SocialPredictionCritic::onPredictions(
  const dynamuhsim_perception_msgs::msg::HumanPredictionArray::SharedPtr msg)
{
  std::vector<dynamuhsim_social_critic::Human> humans;
  humans.reserve(msg->humans.size());
  float dt = 0.4f;
  for (const auto & h : msg->humans) {
    dynamuhsim_social_critic::Human hh;
    for (const auto & m : h.modes) {
      dynamuhsim_social_critic::Mode mm;
      mm.weight = m.weight;
      mm.dt = m.dt;
      mm.x.assign(m.x.begin(), m.x.end());
      mm.y.assign(m.y.begin(), m.y.end());
      dt = m.dt;
      hh.modes.push_back(std::move(mm));
    }
    humans.push_back(std::move(hh));
  }
  std::lock_guard<std::mutex> lk(mtx_);
  humans_.swap(humans);
  q_.assign(msg->conformal_radius.begin(), msg->conformal_radius.end());
  q_dt_ = dt;
  stamp_ = msg->header.stamp;
  pred_frame_ = msg->header.frame_id;
}

void SocialPredictionCritic::score(CriticData & data)
{
  if (!enabled_) {return;}

  std::vector<dynamuhsim_social_critic::Human> humans;
  std::vector<float> q;
  float q_dt;
  rclcpp::Time stamp;
  std::string frame;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (humans_.empty()) {return;}
    humans = humans_;
    q = q_;
    q_dt = q_dt_;
    stamp = stamp_;
    frame = pred_frame_;
  }

  const auto now = clock_->now();
  // Dự báo phải cùng frame với quỹ đạo MPPI (global_frame của local costmap, thường là odom).
  if (frame != costmap_ros_->getGlobalFrameID()) {
    if ((now - last_warn_).seconds() > 2.0) {
      RCLCPP_WARN(
        logger_, "Prediction frame '%s' != costmap frame '%s': bỏ qua critic xã hội",
        frame.c_str(), costmap_ros_->getGlobalFrameID().c_str());
      last_warn_ = now;
    }
    return;
  }
  const float age = static_cast<float>((now - stamp).seconds());
  if (age > stale_timeout_ || age < -0.2f) {
    // Dự báo cũ: không dùng. CostCritic + collision_monitor vẫn bảo vệ.
    return;
  }
  if (!use_conformal_) {q.clear();}

  const auto & X = data.trajectories.x;  // [batch, time_steps], row-major
  const auto & Y = data.trajectories.y;
  const size_t B = X.shape(0);
  const size_t T = X.shape(1);
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);

  if (!model_.prepare(humans, q, q_dt, age, data.model_dt, T, rx, ry)) {return;}

  for (size_t b = 0; b < B; ++b) {
    float c = model_.trajectoryCost(&X(b, 0), &Y(b, 0));
    if (power_ > 1u) {c = std::pow(c, static_cast<float>(power_));}
    data.costs(b) += c;
  }
}

}  // namespace mppi::critics

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mppi::critics::SocialPredictionCritic, mppi::critics::CriticFunction)
