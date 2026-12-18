// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/src/winding_critic.cpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs.
#include "dynamuhsim_social_critic/winding_critic.hpp"

#include <cmath>
#include <utility>

namespace mppi::critics
{

void WindingCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  dynamuhsim_social_critic::WindingParams p;
  getParam(weight_, "cost_weight", 1.0f);
  getParam(p.progress_weight, "progress_weight", 1.0f);
  getParam(p.side_weight, "side_weight", 4.0f);
  getParam(p.lambda_ref, "lambda_ref", 0.25f);
  getParam(p.max_progress_ratio, "max_progress_ratio", 2.0f);
  getParam(p.active_radius, "active_radius", 4.0f);
  getParam(p.behind_margin, "behind_margin", 0.3f);
  getParam(p.min_mode_weight, "min_mode_weight", 0.1f);
  getParam(p.stride, "stride", 4);
  getParam(p.min_clearance, "min_clearance", 0.45f);
  getParam(p.motion_gain, "motion_gain", 1.0f);
  getParam(p.miss_scale, "miss_scale", 0.5f);
  getParam(p.min_rel_speed, "min_rel_speed", 0.15f);
  getParam(p.motion_horizon, "motion_horizon", 1.2f);
  getParam(p.yaw_gain, "yaw_gain", 1.0f);
  getParam(p.yaw_saturation, "yaw_saturation", 0.35f);
  getParam(p.yaw_facing_cos, "yaw_facing_cos", 0.5f);
  getParam(p.yaw_max_std, "yaw_max_std", 0.6f);
  getParam(p.commit_gain, "commit_gain", 1.0f);
  getParam(p.commit_lambda_scale, "commit_lambda_scale", 0.06f);
  getParam(p.deadband, "deadband", 0.15f);
  getParam(p.switch_hysteresis, "switch_hysteresis", 0.3f);
  getParam(stale_timeout_, "stale_timeout", 0.6f);
  getParam(use_yaw_, "use_yaw", true);
  getParam(yaw_max_age_, "yaw_max_age", 0.5f);
  getParam(pred_topic_, "topic", std::string("/social/predictions"));
  getParam(track_topic_, "track_topic", std::string("/social/tracks"));
  if (p.lambda_ref <= 1e-3f) {p.lambda_ref = 0.25f;}
  model_.setParams(p);

  auto node = parent_.lock();
  clock_ = node->get_clock();
  pred_sub_ = node->create_subscription<dynamuhsim_perception_msgs::msg::HumanPredictionArray>(
    pred_topic_, rclcpp::SensorDataQoS(),
    std::bind(&WindingCritic::onPredictions, this, std::placeholders::_1));
  if (use_yaw_) {
    track_sub_ = node->create_subscription<dynamuhsim_perception_msgs::msg::HumanTrackArray>(
      track_topic_, 10, std::bind(&WindingCritic::onTracks, this, std::placeholders::_1));
  }

  RCLCPP_INFO(
    logger_, "WindingCritic: topic=%s yaw=%s(%s) weight=%.2f progress=%.2f side=%.2f lambda_ref=%.2f",
    pred_topic_.c_str(), use_yaw_ ? "on" : "off", track_topic_.c_str(), weight_,
    p.progress_weight, p.side_weight, p.lambda_ref);
}

void WindingCritic::onPredictions(const dynamuhsim_perception_msgs::msg::HumanPredictionArray::SharedPtr msg)
{
  std::vector<dynamuhsim_social_critic::WindingHuman> humans;
  humans.reserve(msg->humans.size());
  for (const auto & h : msg->humans) {
    dynamuhsim_social_critic::WindingHuman hh;
    hh.id = h.id;
    for (const auto & m : h.modes) {
      dynamuhsim_social_critic::Mode mm;
      mm.weight = m.weight;
      mm.dt = m.dt;
      mm.x.assign(m.x.begin(), m.x.end());
      mm.y.assign(m.y.begin(), m.y.end());
      hh.modes.push_back(std::move(mm));
    }
    humans.push_back(std::move(hh));
  }
  std::lock_guard<std::mutex> lk(mtx_);
  humans_.swap(humans);
  stamp_ = msg->header.stamp;
  pred_frame_ = msg->header.frame_id;
}

void WindingCritic::onTracks(const dynamuhsim_perception_msgs::msg::HumanTrackArray::SharedPtr msg)
{
  std::unordered_map<uint32_t, Yaw> yaws;
  const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
  for (const auto & t : msg->tracks) {
    if (!t.has_yaw) {continue;}
    yaws[t.id] = Yaw{t.yaw, t.yaw_std, stamp};
  }
  std::lock_guard<std::mutex> lk(mtx_);
  yaws_.swap(yaws);
  track_frame_ = msg->header.frame_id;
}

void WindingCritic::score(CriticData & data)
{
  if (!enabled_) {return;}

  std::vector<dynamuhsim_social_critic::WindingHuman> humans;
  rclcpp::Time stamp;
  std::string frame;
  std::unordered_map<uint32_t, Yaw> yaws;
  std::string track_frame;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (humans_.empty()) {return;}
    humans = humans_;
    stamp = stamp_;
    frame = pred_frame_;
    yaws = yaws_;
    track_frame = track_frame_;
  }

  const auto now = clock_->now();
  const auto & gframe = costmap_ros_->getGlobalFrameID();
  if (frame != gframe) {
    if ((now - last_warn_).seconds() > 2.0) {
      RCLCPP_WARN(
        logger_, "Prediction frame '%s' != costmap frame '%s': bỏ qua WindingCritic",
        frame.c_str(), gframe.c_str());
      last_warn_ = now;
    }
    return;
  }
  const float age = static_cast<float>((now - stamp).seconds());
  if (age > stale_timeout_ || age < -0.2f) {return;}

  // Gắn yaw thân (từ leg_pose_tracker qua human_tracker) theo id track == id dự báo.
  if (use_yaw_ && track_frame == gframe) {
    for (auto & h : humans) {
      const auto it = yaws.find(h.id);
      if (it == yaws.end()) {continue;}
      if ((now - it->second.stamp).seconds() > yaw_max_age_) {continue;}
      h.has_yaw = true;
      h.yaw = it->second.yaw;
      h.yaw_std = it->second.yaw_std;
    }
  }

  const auto & X = data.trajectories.x;
  const auto & Y = data.trajectories.y;
  const size_t B = X.shape(0);
  const size_t T = X.shape(1);
  const auto & pose = data.state.pose.pose;
  const float rx = static_cast<float>(pose.position.x);
  const float ry = static_cast<float>(pose.position.y);
  const auto & q = pose.orientation;
  const float ryaw = static_cast<float>(
    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));

  // Vận tốc robot (thân) -> frame toàn cục.
  const float bvx = static_cast<float>(data.state.speed.linear.x);
  const float bvy = static_cast<float>(data.state.speed.linear.y);
  const float cy = std::cos(ryaw), sy = std::sin(ryaw);
  const float rvx = cy * bvx - sy * bvy, rvy = sy * bvx + cy * bvy;

  if (!model_.prepare(humans, age, data.model_dt, T, rx, ry, ryaw, rvx, rvy)) {return;}

  if ((now - last_log_).seconds() > 1.0) {
    for (const auto & in : model_.intents()) {
      RCLCPP_DEBUG(
        logger_, "winding id=%u sigma=%+d kappa=%.2f S=%+.2f (m=%+.2f y=%+.2f c=%+.2f) lambda_past=%+.3f",
        in.id, in.sigma, in.kappa, in.score, in.motion, in.yaw, in.commit, in.lambda_past);
    }
    last_log_ = now;
  }

  for (size_t b = 0; b < B; ++b) {
    data.costs(b) += weight_ * model_.trajectoryCost(&X(b, 0), &Y(b, 0));
  }
}

}  // namespace mppi::critics

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mppi::critics::WindingCritic, mppi::critics::CriticFunction)
