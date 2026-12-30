#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace dynamuhsim_navigation
{

class TraversabilityLayer : public nav2_costmap_2d::Layer
{
public:
  bool isClearable() override {return false;}
  void reset() override {current_ = true;}

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    // Nav2 recomposes this area from the other layers, including when our
    // sample disappears. Inflation also expands these bounds as needed.
    previous_bounds_.includeIn(min_x, min_y, max_x, max_y);
    previous_bounds_ = {};
    projected_.clear();
    footprint_.clear();
    if (!enabled_) {
      return;
    }
    if (clear_footprint_) {
      nav2_costmap_2d::transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(), footprint_);
      for (const auto & corner : footprint_) {
        previous_bounds_.add(corner.x, corner.y, layered_costmap_->getCostmap()->getResolution());
      }
      previous_bounds_.includeIn(min_x, min_y, max_x, max_y);
    }

    std::shared_ptr<const Sample> sample;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sample = latest_;
    }
    if (!sample || sample->hazards.empty() ||
      !isFresh(sample->stamp, clock_->now()) ||
      std::chrono::duration<double>(std::chrono::steady_clock::now() - sample->received).count() >
      max_age_)
    {
      return;
    }

    double x = sample->x;
    double y = sample->y;
    double yaw = sample->yaw;
    const auto & target = layered_costmap_->getGlobalFrameID();
    if (sample->frame != target) {
      try {
        const auto pose = tf_->lookupTransform(
          target, sample->frame, sample->stamp, rclcpp::Duration::from_seconds(0.0)).transform;
        const auto & q = pose.rotation;
        const double heading = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const double c = std::cos(heading);
        const double s = std::sin(heading);
        x = pose.translation.x + c * sample->x - s * sample->y;
        y = pose.translation.y + s * sample->x + c * sample->y;
        yaw += heading;
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Traversability grid TF: %s", error.what());
        return;
      }
    }

    cos_yaw_ = std::cos(yaw);
    sin_yaw_ = std::sin(yaw);
    half_cell_ = 0.5 * sample->resolution;
    extent_ = half_cell_ * (std::abs(cos_yaw_) + std::abs(sin_yaw_));
    const double padding = extent_ + 0.5 * layered_costmap_->getCostmap()->getResolution();
    projected_.reserve(sample->hazards.size());
    for (const auto & hazard : sample->hazards) {
      const double wx = x + cos_yaw_ * hazard.x - sin_yaw_ * hazard.y;
      const double wy = y + sin_yaw_ * hazard.x + cos_yaw_ * hazard.y;
      projected_.push_back({wx, wy, hazard.cost});
      previous_bounds_.add(wx, wy, padding);
    }
    previous_bounds_.includeIn(min_x, min_y, max_x, max_y);
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) override
  {
    // The floor under the robot is free, whatever the saved map says. The obstacle and voxel layers already
    // clear their own cells there, but the static layer cannot: one speck left by mapping, or a wall shifted
    // by a few centimetres of localisation error, made every trajectory and every recovery a collision.
    // Keepout zones are drawn after this layer and stay.
    if (footprint_.size() >= 3) {
      master.setConvexPolygonCost(footprint_, nav2_costmap_2d::FREE_SPACE);
    }
    const double half_master = 0.5 * master.getResolution();
    const double projected_master = half_master * (std::abs(cos_yaw_) + std::abs(sin_yaw_));
    // Ignore contacts with zero overlap area, including rounding at shared edges.
    constexpr double tolerance = 1e-9;
    for (const auto & hazard : projected_) {
      int start_i, start_j, end_i, end_j;
      master.worldToMapEnforceBounds(hazard.x - extent_, hazard.y - extent_, start_i, start_j);
      master.worldToMapEnforceBounds(hazard.x + extent_, hazard.y + extent_, end_i, end_j);
      for (int j = std::max(min_j, start_j); j < max_j && j <= end_j; ++j) {
        for (int i = std::max(min_i, start_i); i < max_i && i <= end_i; ++i) {
          double mx, my;
          master.mapToWorld(i, j, mx, my);
          const double dx = mx - hazard.x;
          const double dy = my - hazard.y;
          if (std::abs(dx) >= extent_ + half_master - tolerance ||
            std::abs(dy) >= extent_ + half_master - tolerance ||
            std::abs(cos_yaw_ * dx + sin_yaw_ * dy) >= half_cell_ + projected_master - tolerance ||
            std::abs(-sin_yaw_ * dx + cos_yaw_ * dy) >= half_cell_ + projected_master - tolerance)
          {
            continue;
          }
          const auto existing = master.getCost(i, j);
          const bool lethal = hazard.cost == nav2_costmap_2d::LETHAL_OBSTACLE;
          if (existing == nav2_costmap_2d::NO_INFORMATION ? lethal : hazard.cost > existing) {
            master.setCost(i, j, hazard.cost);
          }
        }
      }
    }
  }

protected:
  void onInitialize() override
  {
    const auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("Traversability layer requires a costmap node");
    }
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("grid_topic", rclcpp::ParameterValue("/traversability/local_grid"));
    declareParameter("edge_topic", rclcpp::ParameterValue("/traversability/edge_evidence"));
    declareParameter("max_age", rclcpp::ParameterValue(0.6));
    declareParameter("suspected_edge_cost", rclcpp::ParameterValue(220));
    declareParameter("clear_footprint", rclcpp::ParameterValue(true));
    std::string grid_topic, edge_topic;
    int edge_cost;
    node->get_parameter(getFullName("enabled"), enabled_);
    node->get_parameter(getFullName("grid_topic"), grid_topic);
    node->get_parameter(getFullName("edge_topic"), edge_topic);
    node->get_parameter(getFullName("max_age"), max_age_);
    node->get_parameter(getFullName("suspected_edge_cost"), edge_cost);
    node->get_parameter(getFullName("clear_footprint"), clear_footprint_);
    if (!std::isfinite(max_age_) || max_age_ <= 0.0 || edge_cost < 1 ||
      edge_cost > nav2_costmap_2d::LETHAL_OBSTACLE ||
      edge_cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE || grid_topic == edge_topic)
    {
      throw std::invalid_argument("Invalid traversability layer topics, max_age or edge cost");
    }
    edge_cost_ = static_cast<unsigned char>(edge_cost);
    // This additive layer can contribute zero costs. Coverage gating belongs
    // to the motion supervisor.
    current_ = true;
    if (enabled_) {
      rclcpp::SubscriptionOptions options;
      options.callback_group = callback_group_;
      const auto qos = rclcpp::QoS(rclcpp::KeepLast(queue_depth)).best_effort();
      grid_sub_ = node->create_subscription<Grid>(
        grid_topic, qos, [this](Grid::ConstSharedPtr msg) {receive(msg, false);}, options);
      edge_sub_ = node->create_subscription<Grid>(
        edge_topic, qos, [this](Grid::ConstSharedPtr msg) {receive(msg, true);}, options);
    }
  }

private:
  using Grid = nav_msgs::msg::OccupancyGrid;
  static constexpr size_t queue_depth = 8;

  struct Hazard
  {
    double x, y;
    unsigned char cost;
  };

  struct Sample
  {
    rclcpp::Time stamp;
    std::chrono::steady_clock::time_point received;
    std::string frame;
    double x, y, yaw, resolution;
    std::vector<Hazard> hazards;
  };

  struct Bounds
  {
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = min_x;
    double max_x = -min_x;
    double max_y = max_x;

    void add(double x, double y, double padding)
    {
      min_x = std::min(min_x, x - padding);
      min_y = std::min(min_y, y - padding);
      max_x = std::max(max_x, x + padding);
      max_y = std::max(max_y, y + padding);
    }

    void includeIn(double * x1, double * y1, double * x2, double * y2) const
    {
      *x1 = std::min(*x1, min_x);
      *y1 = std::min(*y1, min_y);
      *x2 = std::max(*x2, max_x);
      *y2 = std::max(*y2, max_y);
    }
  };

  bool isFresh(const rclcpp::Time & stamp, const rclcpp::Time & now) const
  {
    const double age = (now - stamp).seconds();
    return stamp.nanoseconds() != 0 && age >= 0.0 && age <= max_age_;
  }

  std::shared_ptr<const Sample> decode(
    const Grid & grid, const Grid & edges, const rclcpp::Time & stamp) const
  {
    const auto & info = grid.info;
    const auto & p = info.origin.position;
    const auto & q = info.origin.orientation;
    const size_t count = static_cast<size_t>(info.width) * info.height;
    if (grid.header.frame_id.empty() || grid.header.frame_id != edges.header.frame_id ||
      info.width != edges.info.width || info.height != edges.info.height ||
      info.origin != edges.info.origin || info.resolution != edges.info.resolution ||
      count == 0 || count > 250000 || count != grid.data.size() || count != edges.data.size() ||
      !std::isfinite(info.resolution) || info.resolution <= 0.0 ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !(std::abs(q.x) < 1e-6 && std::abs(q.y) < 1e-6 &&
      std::abs(q.z * q.z + q.w * q.w - 1.0) < 1e-4))
    {
      return {};
    }

    auto sample = std::make_shared<Sample>(Sample{
      stamp, std::chrono::steady_clock::now(), grid.header.frame_id, p.x, p.y,
      std::atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z), info.resolution, {}});
    for (size_t index = 0; index < count; ++index) {
      const auto state = grid.data[index];
      const auto edge = edges.data[index];
      if ((state != -1 && state != 0 && state != 100) ||
        (edge != -1 && edge != 0 && edge != 100) || (edge == 100 && state != 100))
      {
        return {};
      }
      if (state == 100) {
        sample->hazards.push_back({
          (index % info.width + 0.5) * sample->resolution,
          (index / info.width + 0.5) * sample->resolution,
          edge == 100 ? edge_cost_ : nav2_costmap_2d::LETHAL_OBSTACLE});
      }
    }
    return sample;
  }

  void receive(const Grid::ConstSharedPtr & msg, bool is_edge)
  {
    const auto now = clock_->now();
    const auto & raw_stamp = msg->header.stamp;
    if (raw_stamp.sec < 0 || raw_stamp.nanosec >= 1000000000u) {
      return;
    }
    const rclcpp::Time stamp(raw_stamp, now.get_clock_type());
    if (!isFresh(stamp, now)) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_ && latest_->stamp <= now && stamp <= latest_->stamp) {
      return;
    }
    auto & incoming = is_edge ? pending_edges_ : pending_grids_;
    auto & other = is_edge ? pending_grids_ : pending_edges_;
    const auto mate = std::find_if(other.begin(), other.end(), [&](const auto & pending) {
        return pending->header.stamp == raw_stamp;
      });
    if (mate == other.end()) {
      if (incoming.size() == queue_depth) {
        incoming.pop_front();
      }
      incoming.push_back(msg);
      return;
    }
    const auto sample = decode(is_edge ? **mate : *msg, is_edge ? *msg : **mate, stamp);
    other.erase(mate);
    if (sample) {
      latest_ = sample;
    } else {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Rejected inconsistent traversability grids");
    }
  }

  double max_age_ = 0.6;
  unsigned char edge_cost_ = 220;
  std::mutex mutex_;
  std::shared_ptr<const Sample> latest_;
  std::deque<Grid::ConstSharedPtr> pending_grids_, pending_edges_;
  rclcpp::Subscription<Grid>::SharedPtr grid_sub_, edge_sub_;

  bool clear_footprint_ = true;
  std::vector<geometry_msgs::msg::Point> footprint_;
  Bounds previous_bounds_;
  std::vector<Hazard> projected_;
  double cos_yaw_ = 1.0, sin_yaw_ = 0.0, half_cell_ = 0.0, extent_ = 0.0;
};

}  // namespace dynamuhsim_navigation

PLUGINLIB_EXPORT_CLASS(dynamuhsim_navigation::TraversabilityLayer, nav2_costmap_2d::Layer)
