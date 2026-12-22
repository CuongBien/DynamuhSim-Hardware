#include <atomic>
#include <memory>
#include <string>
#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "grid.hpp"

namespace mppi::critics
{
class SocialGridCritic : public CriticFunction
{
  using Grid = social_grid::Grid;
  struct Cache {Grid::ConstSharedPtr grid;};
  std::shared_ptr<Cache> cache_ = std::make_shared<Cache>();
  rclcpp::Subscription<Grid>::SharedPtr sub_;
  rclcpp::Clock::SharedPtr clock_;
  double weight_, max_age_;
  bool reported_ = false;

public:
  void initialize() override
  {
    auto node = parent_.lock();
    clock_ = node->get_clock();
    auto param = parameters_handler_->getParamGetter(name_);
    std::string topic;
    param(topic, "topic", std::string("social/grid"), ParameterType::Static);
    param(weight_, "cost_weight", 6.0, ParameterType::Static);
    param(max_age_, "max_age", 0.25, ParameterType::Static);
    if (!(weight_ >= 0 && std::isfinite(weight_) && max_age_ > 0 && max_age_ < 1.2)) {
      throw std::invalid_argument("Invalid SocialGridCritic parameters");
    }
    sub_ = node->create_subscription<Grid>(
      topic, rclcpp::QoS(1).best_effort(),
      [cache = cache_, frame = costmap_ros_->getGlobalFrameID()](Grid::ConstSharedPtr g) {
        if (g->header.frame_id != frame || !social_grid::valid(*g)) {
          g.reset();
        }
        std::atomic_store(&cache->grid, g);
      });
  }

  void score(CriticData & data) override
  {
    if (!enabled_ || weight_ == 0.) {return;}
    const auto g = std::atomic_load(&cache_->grid);
    const double age = g ? (clock_->now() - rclcpp::Time(
        g->header.stamp, clock_->get_clock_type())).seconds() : -1.;
    if (age < 0 || age > max_age_) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 3000, "Social grid unavailable, using base critics only");
      return;
    }
    const auto & traj = data.trajectories;
    const size_t steps = traj.x.shape(1);
    size_t used = 0;
    const double limit = social_grid::horizon(*g) + 1.e-6;
    while (used < steps && age + (used + 1) * data.model_dt <= limit) {++used;}
    if (!used) {return;}
    float low = g->cost_scale, high = 0.f;
    for (size_t b = 0; b < traj.x.shape(0); ++b) {
      float cost = 0.f;
      for (size_t s = 0; s < used; ++s) {
        cost += social_grid::sample(
          *g, traj.x(b, s), traj.y(b, s), age + (s + 1) * data.model_dt);
      }
      cost /= used;
      data.costs(b) += static_cast<float>(weight_) * cost;
      low = std::min(cost, low);
      high = std::max(cost, high);
    }
    if (!reported_ && high > low + 1.e-5f) {
      RCLCPP_INFO(logger_, "SocialGridCritic active, weighted spread %.6f", weight_ * (high-low));
      reported_ = true;
    }
  }
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::SocialGridCritic, mppi::critics::CriticFunction)
