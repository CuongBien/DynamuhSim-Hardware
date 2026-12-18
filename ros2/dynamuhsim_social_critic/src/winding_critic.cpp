// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/src/winding_critic.cpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs;
//          thêm đầu ra demo: /social/intent_grid, /social/intent_markers, /social/intent_decision.
#include "dynamuhsim_social_critic/winding_critic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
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
  getParam(publish_intent_, "publish_intent", true);
  float intent_rate = 5.0f;
  getParam(intent_rate, "intent_rate", 5.0f);
  intent_period_ = intent_rate > 0.0f ? 1.0f / intent_rate : 0.2f;
  getParam(grid_p_.size, "intent_grid_size", 6.0f);
  getParam(grid_p_.resolution, "intent_grid_resolution", 0.05f);
  getParam(grid_p_.lobe_shift, "intent_lobe_shift", 0.5f);
  getParam(grid_p_.lobe_radius, "intent_lobe_radius", 0.4f);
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

  if (publish_intent_) {
    // Publisher thường (không lifecycle) để không phải chờ activate của controller_server.
    // Lưới: reliable + transient_local, khớp QoS mặc định của display Map trong RViz.
    grid_pub_ = rclcpp::create_publisher<nav_msgs::msg::OccupancyGrid>(
      node, "/social/intent_grid", rclcpp::QoS(1).reliable().transient_local());
    marker_pub_ = rclcpp::create_publisher<visualization_msgs::msg::MarkerArray>(
      node, "/social/intent_markers", rclcpp::QoS(5));
    decision_pub_ = rclcpp::create_publisher<std_msgs::msg::String>(
      node, "/social/intent_decision", rclcpp::QoS(10));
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
    if (humans_.empty()) {
      clearIntent(clock_->now());
      return;
    }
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
  if (age > stale_timeout_ || age < -0.2f) {
    clearIntent(now);
    return;
  }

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

  if (!model_.prepare(humans, age, data.model_dt, T, rx, ry, ryaw, rvx, rvy)) {
    clearIntent(now);
    return;
  }
  publishIntent(now, gframe, rx, ry, ryaw, humans);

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

namespace
{
using dynamuhsim_social_critic::IntentPath;
using dynamuhsim_social_critic::WindingHuman;

// Mode có trọng số lớn nhất của người id (để vẽ quỹ đạo dự báo).
IntentPath bestPath(const std::vector<WindingHuman> & humans, uint32_t id)
{
  IntentPath p;
  for (const auto & h : humans) {
    if (h.id != id) {continue;}
    const dynamuhsim_social_critic::Mode * best = nullptr;
    for (const auto & m : h.modes) {
      if (m.x.size() == m.y.size() && (!best || m.weight > best->weight)) {best = &m;}
    }
    if (best) {
      p.x = best->x;
      p.y = best->y;
    }
    break;
  }
  return p;
}

visualization_msgs::msg::Marker baseMarker(
  const std::string & frame, const rclcpp::Time & now, const std::string & ns, int id, int type)
{
  visualization_msgs::msg::Marker mk;
  mk.header.frame_id = frame;
  mk.header.stamp = now;
  mk.ns = ns;
  mk.id = id;
  mk.type = type;
  mk.action = visualization_msgs::msg::Marker::ADD;
  mk.pose.orientation.w = 1.0;
  mk.lifetime = rclcpp::Duration::from_seconds(1.0);
  return mk;
}

geometry_msgs::msg::Point pt(float x, float y, float z = 0.05f)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}
}  // namespace

void WindingCritic::publishIntent(
  const rclcpp::Time & now, const std::string & frame, float rx, float ry, float ryaw,
  const std::vector<dynamuhsim_social_critic::WindingHuman> & humans)
{
  if (!publish_intent_ || (now - last_intent_).seconds() < intent_period_) {return;}
  last_intent_ = now;
  namespace dsc = dynamuhsim_social_critic;
  using visualization_msgs::msg::Marker;
  const auto & intents = model_.intents();

  // 1) Lưới chiếm dụng theo ý định.
  std::vector<IntentPath> paths;
  paths.reserve(intents.size());
  for (const auto & in : intents) {paths.push_back(bestPath(humans, in.id));}
  const auto g = dsc::paintIntentGrid(rx, ry, ryaw, intents, paths, grid_p_);
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = frame;
  grid.header.stamp = now;
  grid.info.map_load_time = now;
  grid.info.resolution = g.resolution;
  grid.info.width = g.width;
  grid.info.height = g.height;
  grid.info.origin.position.x = g.origin_x;
  grid.info.origin.position.y = g.origin_y;
  grid.info.origin.orientation.w = 1.0;
  grid.data = g.data;
  grid_pub_->publish(grid);
  last_grid_ = grid;

  // 2) Marker + 3) dòng quyết định.
  visualization_msgs::msg::MarkerArray arr;
  Marker clear;
  clear.header.frame_id = frame;
  clear.action = Marker::DELETEALL;
  arr.markers.push_back(clear);

  std::string line;
  int k = 0;
  const dsc::WindingIntent * lead = nullptr;  // người gần robot nhất có phía rõ ràng
  float lead_d2 = 1e9f;
  for (const auto & in : intents) {
    const bool sided = in.sigma != 0;
    // Màu: người -> TRÁI = cam, người -> PHẢI = xanh dương, chưa rõ = xám.
    const float cr = sided ? (in.sigma > 0 ? 1.0f : 0.1f) : 0.6f;
    const float cg = sided ? (in.sigma > 0 ? 0.5f : 0.5f) : 0.6f;
    const float cb = sided ? (in.sigma > 0 ? 0.0f : 1.0f) : 0.6f;

    auto txt = baseMarker(frame, now, "intent_text", k, Marker::TEXT_VIEW_FACING);
    txt.pose.position = pt(in.hx, in.hy, 1.9f);
    txt.scale.z = 0.22;
    txt.color.r = cr;
    txt.color.g = cg;
    txt.color.b = cb;
    txt.color.a = 1.0;
    char buf[160];
    std::snprintf(
      buf, sizeof(buf), "#%u  PERSON->%s  ROBOT PASS %s  k=%.2f", in.id,
      dsc::personIntentSide(in.sigma), dsc::robotPassSide(in.sigma), in.kappa);
    txt.text = buf;
    arr.markers.push_back(txt);

    if (sided) {
      float lx, ly, px, py;
      dsc::lobeCenter(in, ryaw, grid_p_, lx, ly);
      dsc::passPoint(in, ryaw, grid_p_, px, py);
      auto a = baseMarker(frame, now, "person_intent", k, Marker::ARROW);
      a.points = {pt(in.hx, in.hy, 0.3f), pt(lx, ly, 0.3f)};
      a.scale.x = 0.06;
      a.scale.y = 0.14;
      a.scale.z = 0.14;
      a.color.r = cr;
      a.color.g = cg;
      a.color.b = cb;
      a.color.a = std::clamp(0.4f + 0.6f * in.kappa, 0.0f, 1.0f);
      arr.markers.push_back(a);

      auto r = baseMarker(frame, now, "robot_pass", k, Marker::ARROW);
      r.points = {pt(rx, ry, 0.15f), pt(px, py, 0.15f)};
      r.scale.x = 0.05;
      r.scale.y = 0.12;
      r.scale.z = 0.12;
      r.color.g = 1.0;
      r.color.a = 0.9;
      arr.markers.push_back(r);

      const float d2 = (in.hx - rx) * (in.hx - rx) + (in.hy - ry) * (in.hy - ry);
      if (d2 < lead_d2) {
        lead_d2 = d2;
        lead = &in;
      }
    }
    std::snprintf(
      buf, sizeof(buf),
      "%sid=%u person->%s robot_pass=%s sigma=%+d kappa=%.2f S=%+.2f (motion=%+.2f yaw=%+.2f commit=%+.2f)",
      line.empty() ? "" : " | ", in.id, dsc::personIntentSide(in.sigma), dsc::robotPassSide(in.sigma),
      in.sigma, in.kappa, in.score, in.motion, in.yaw, in.commit);
    line += buf;
    ++k;
  }

  auto banner = baseMarker(frame, now, "decision", 0, Marker::TEXT_VIEW_FACING);
  banner.pose.position = pt(rx, ry, 1.2f);
  banner.scale.z = 0.3;
  banner.color.g = 1.0;
  banner.color.r = lead ? 0.2f : 0.7f;
  banner.color.b = lead ? 0.2f : 0.7f;
  banner.color.a = 1.0;
  banner.text = lead ? std::string("PASS ") + dsc::robotPassSide(lead->sigma) : std::string("NO SIDE YET");
  arr.markers.push_back(banner);
  marker_pub_->publish(arr);

  std_msgs::msg::String s;
  s.data = line;
  decision_pub_->publish(s);
  intent_shown_ = true;
}

void WindingCritic::clearIntent(const rclcpp::Time & now)
{
  if (!publish_intent_ || !intent_shown_) {return;}
  intent_shown_ = false;
  last_grid_.header.stamp = now;
  std::fill(last_grid_.data.begin(), last_grid_.data.end(), 0);
  grid_pub_->publish(last_grid_);
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = last_grid_.header.frame_id;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);
  marker_pub_->publish(arr);
  std_msgs::msg::String s;
  s.data = "no humans in range";
  decision_pub_->publish(s);
}

}  // namespace mppi::critics

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mppi::critics::WindingCritic, mppi::critics::CriticFunction)
