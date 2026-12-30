#include <atomic>
#include <memory>
#include <string>
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "mecanum_social_grid/msg/social_decision.hpp"
#include "predictive.hpp"
#include "social_v4.hpp"
#include "risk.hpp"
#include "escape.hpp"
#include "courtesy.hpp"
#include "lane.hpp"

namespace mppi::critics
{
namespace v3 = social_grid::v3;
namespace v4 = social_grid::v4;
namespace risk = social_grid::risk;
namespace escape = social_grid::escape;
namespace courtesy = social_grid::courtesy;
namespace lane = social_grid::lane;

class SocialGridCritic : public CriticFunction
{
  using Grid = social_grid::Grid;
  using Decision = mecanum_social_grid::msg::SocialDecision;
  struct Cache {Grid::ConstSharedPtr grid;};
  std::shared_ptr<Cache> cache_ = std::make_shared<Cache>();
  rclcpp::Subscription<Grid>::SharedPtr sub_;
  rclcpp::Publisher<Decision>::SharedPtr pub_;
  rclcpp::Clock::SharedPtr clock_;
  double weight_, max_age_, proximity_ = 2.;
  bool reported_ = false, predictive_ = false, joint_ = true, risk_ = false;
  v3::Config cfg_;
  v3::Memory memory_;
  v4::Memory memory4_;
  escape::Config escape_;
  escape::Memory stuck_;
  courtesy::Config courtesy_;
  courtesy::Memory aside_;
  lane::Config lane_;
  lane::Memory pass_;
  // MPPI scores its trajectories in several rounds per control cycle. The plan is the same in all of them.
  struct Cycle
  {
    double now = -1., x = 0., y = 0., vx = 0.;
    int64_t pose = -1;
    std::shared_ptr<const Grid> grid;
    v3::Reference ref;
    v4::Plan social;
    risk::Crowd crowd;
    escape::Result way;
    bool joint = false, risky = false;
  } cycle_;
  int64_t last_report_ = 0;

  bool clear(const v3::Reference & ref)
  {
    const auto footprint = costmap_ros_->getRobotFootprint();
    if (footprint.size() < 3) {return false;}
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap_);
    for (int i = 0; i <= v3::steps; ++i) {
      const auto p = ref.xy[i], dir = ref.direction[i];
      unsigned int x, y;
      if (!costmap_->worldToMap(p.x, p.y, x, y) ||
        costmap_->getCost(x, y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
        // The inscribed band applies to the centre. Only a lethal cell under the edge is a collision.
        checker.footprintCostAtPose(p.x, p.y, std::atan2(dir.y, dir.x), footprint) >=
        nav2_costmap_2d::LETHAL_OBSTACLE) {return false;}
    }
    return true;
  }

  // For ways out of a deadlock: the footprint with a margin on known, unoccupied cells, and its centre too.
  auto spacious()
  {
    using Checker = nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>;
    const auto footprint = costmap_ros_->getRobotFootprint();
    return [this, footprint, checker = Checker(costmap_)](v3::Point p, double yaw, double margin) mutable {
             unsigned int x, y;
             if (footprint.size() < 3 || !costmap_->worldToMap(p.x, p.y, x, y) ||
               costmap_->getCost(x, y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
               checker.footprintCostAtPose(p.x, p.y, yaw, footprint) >= nav2_costmap_2d::LETHAL_OBSTACLE) {return false;}
             if (margin <= 0.) {return true;}
             auto wider = footprint;
             nav2_costmap_2d::padFootprint(wider, margin);
             return checker.footprintCostAtPose(p.x, p.y, yaw, wider) < nav2_costmap_2d::LETHAL_OBSTACLE;
           };
  }

  // The route from beside the robot, and the robot's signed offset to the left of it.
  std::pair<std::vector<v3::Point>, double> route_ahead(const CriticData & data)
  {
    const auto & pos = data.state.pose.pose.position;
    std::vector<v3::Point> path{{pos.x, pos.y}};
    const auto & route = data.path;
    size_t first = 0;
    double nearest = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < route.x.size(); ++i) {
      const v3::Point p{route.x(i), route.y(i)};
      const double d = (p-path.front()).squared();
      if (d < nearest) {first = i; nearest = d;}
    }
    for (size_t i = first; i < route.x.size(); ++i) {
      const v3::Point p{route.x(i), route.y(i)};
      if ((p-path.back()).squared() > 1.e-4) {path.push_back(p);}
    }
    // Follow the route from beside the robot and pass its lateral offset separately.
    double start = 0.;
    if (path.size() > 2) {
      const auto along = path[2]-path[1];
      const auto left = along.left()*(1./std::sqrt(along.squared()));
      start = (path[0]-path[1]).dot(left);
      path[0] = path[0]-left*start;
    }
    return {path, start};
  }

  void report(
    const rclcpp::Time & now, const Grid * grid, double age,
    const v3::Reference & ref, const char * action, double spread, const v4::Plan * social = nullptr,
    const escape::Result * way = nullptr)
  {
    if (!pub_ || (now.nanoseconds() >= last_report_ &&
      now.nanoseconds()-last_report_ < 50000000)) {return;}
    last_report_ = now.nanoseconds();
    Decision d;
    d.header.frame_id = costmap_ros_->getGlobalFrameID();
    d.header.stamp = now;
    if (grid) {d.observation_stamp = grid->header.stamp;}
    d.action = action;
    const auto & c = ref.nominal;
    d.track_id = c.id;
    d.hypothesis = !c.id ? "none" : (c.neural ? "model" : "velocity");
    d.ttc_s = c.ttc;
    d.tcpa_s = c.tcpa;
    d.dcpa_m = c.id ? c.distance : -1.;
    d.target_speed_mps = ref.speed;
    d.lateral_offset_m = ref.offset;
    d.grid_age_s = age;
    d.weighted_spread = spread;
    if (social) {
      const auto & n = social->nominal;
      d.track_id = n.id;
      d.hypothesis = !n.id ? "none" : cfg_.near >= 3.5 ? "dual" : social->immediate ? "near" : "far";
      d.ttc_s = n.ttc;
      d.tcpa_s = n.tcpa;
      d.dcpa_m = n.id ? n.distance : -1.;
      d.conflict_probability = n.id ? n.probability : -1.;
      d.person_left_probability = social->left;
      d.risk = social->risk;
      d.risk_after = social->after;
      d.group = social->grouped;
    }
    if (way) {
      d.stuck_s = way->stuck_s;
      d.escape = way->state;
    }
    pub_->publish(d);
  }

  escape::Result leave_deadlock(
    const CriticData & data, const std::vector<v3::Point> & path, double start, const std::vector<v4::Person> & people, double now)
  {
    if (escape_.after <= 0.) {return {};}
    const auto & pose = data.state.pose.pose;
    const auto & q = pose.orientation;
    const v3::Point here{pose.position.x, pose.position.y};
    const double yaw = std::atan2(2.*(q.w*q.z + q.x*q.y), 1.-2.*(q.y*q.y + q.z*q.z));
    const double room = std::hypot(data.goal.position.x-here.x, data.goal.position.y-here.y);
    return escape::step(now, here, yaw, path, start, room, people, cfg_, escape_, stuck_, spacious());
  }

  escape::Result give_way(
    const CriticData & data, const std::vector<v3::Point> & path, double start, const v4::Plan & plan,
    const std::vector<v4::Person> & people, double now)
  {
    if (courtesy_.crowd <= 0.) {return {};}
    const auto & pose = data.state.pose.pose;
    const auto & q = pose.orientation;
    const double yaw = std::atan2(2.*(q.w*q.z + q.x*q.y), 1.-2.*(q.y*q.y + q.z*q.z));
    const auto r = courtesy::step(now, {pose.position.x, pose.position.y}, yaw, path, start, plan, people, cfg_, courtesy_,
        escape_, aside_, spacious());
    escape::Result way;
    way.moving = r.moving;
    way.ref = r.ref;
    way.state = r.state;
    return way;
  }

  escape::Result pass_in_corridor(
    const CriticData & data, const std::vector<v3::Point> & path, const std::vector<v4::Person> & people, double now)
  {
    if (lane_.ahead <= 0. || path.size() < 2) {return {};}
    const auto & pose = data.state.pose.pose;
    const auto & q = pose.orientation;
    const auto & v = data.state.speed.linear;
    const v3::Point here{pose.position.x, pose.position.y};
    const double yaw = std::atan2(2.*(q.w*q.z + q.x*q.y), 1.-2.*(q.y*q.y + q.z*q.z));
    const double room = std::hypot(data.goal.position.x-here.x, data.goal.position.y-here.y);
    auto open = [this](v3::Point p) {
        unsigned int x, y;
        return costmap_->worldToMap(p.x, p.y, x, y) && costmap_->getCost(x, y) < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
      };
    auto occupied = [this](v3::Point p, bool alone) -> std::optional<v3::Point> {
        v3::Point sum;
        int count = 0, around = 0;
        for (double x = -0.42; x <= 0.421; x += 0.03) {
          for (double y = -0.42; y <= 0.421; y += 0.03) {
            unsigned int i, j;
            if (x*x + y*y <= 0.1765 && costmap_->worldToMap(p.x+x, p.y+y, i, j) &&
              costmap_->getCost(i, j) == nav2_costmap_2d::LETHAL_OBSTACLE) {
              if (x*x + y*y <= 0.0901) {sum = sum + v3::Point{p.x+x, p.y+y}; ++count;} else {++around;}
            }
          }
        }
        if (!count || (alone && around > 0.25*count)) {return std::nullopt;}
        return sum*(1./count);
      };
    return lane::step(now, here, yaw, v.x, path, room, people, cfg_, lane_, pass_, open, spacious(), occupied);
  }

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
    param(predictive_, "predictive", false, ParameterType::Static);
    if (predictive_) {
      param(cfg_.cruise, "cruise_speed", 0.48, ParameterType::Static);
      param(cfg_.lateral, "lateral_speed", 0.0, ParameterType::Static);
      param(cfg_.radius, "separation", 0.65, ParameterType::Static);
      param(cfg_.decel, "deceleration", 0.30, ParameterType::Static);
      param(cfg_.passing, "passing_separation", 0.45, ParameterType::Static);
      param(cfg_.veto, "model_veto", true, ParameterType::Static);
      param(cfg_.near, "near_horizon", 3.5, ParameterType::Static);
      param(cfg_.far_enter, "far_enter", 0.20, ParameterType::Static);
      param(cfg_.enter, "enter_probability", 0.20, ParameterType::Static);
      param(cfg_.accept, "accept_probability", 0.15, ParameterType::Static);
      param(cfg_.error, "scenario_error", 0.05, ParameterType::Static);
      param(cfg_.error_growth, "scenario_error_growth", 0.06, ParameterType::Static);
      param(proximity_, "proximity_weight", 2.0, ParameterType::Static);
      param(cfg_.far_confirm, "far_confirm", 0.0, ParameterType::Static);
      param(cfg_.far_speed, "far_speed", 0.0, ParameterType::Static);
      param(risk_, "risk_aware", false, ParameterType::Static);  // risk.hpp instead of the probabilities of social_v4.hpp
      param(cfg_.body, "contact_distance", 0.45, ParameterType::Static);
      param(cfg_.comfort, "comfort_harm", 0.25, ParameterType::Static);
      param(cfg_.calm, "calm_harm", 0.4, ParameterType::Static);
      param(cfg_.fast, "fast_speed", 1.4, ParameterType::Static);
      param(cfg_.still, "standing_harm", 0.4, ParameterType::Static);
      param(cfg_.agility, "agility", 0.75, ParameterType::Static);
      param(cfg_.follow, "follow_cost", 8.0, ParameterType::Static);
      param(cfg_.near_tail, "near_tail", 0.25, ParameterType::Static);
      param(cfg_.far_tail, "far_tail", 1.0, ParameterType::Static);
      param(cfg_.fade, "far_fade", 0.3, ParameterType::Static);
      param(cfg_.averse, "risk_aversion", 0.5, ParameterType::Static);
      param(cfg_.near_harm, "near_harm", 0.3, ParameterType::Static);
      param(cfg_.far_harm, "far_harm", 0.2, ParameterType::Static);
      param(cfg_.recourse, "recourse", 0.6, ParameterType::Static);
      param(cfg_.hit, "harm_cost", 6.0, ParameterType::Static);
      param(cfg_.aside, "aside_cost", 0.5, ParameterType::Static);
      param(cfg_.slow, "slow_cost", 0.5, ParameterType::Static);
      param(cfg_.change, "change_cost", 0.4, ParameterType::Static);
      param(cfg_.back, "back_speed", 0.10, ParameterType::Static);
      param(cfg_.together, "group_distance", 1.5, ParameterType::Static);
      param(escape_.after, "stuck_after", 0.0, ParameterType::Static);  // 0: no way out of a deadlock from here
      param(escape_.patience, "stuck_patience", 5.0, ParameterType::Static);
      param(escape_.margin, "escape_margin", 0.04, ParameterType::Static);
      param(escape_.most_back, "escape_back", 0.40, ParameterType::Static);
      param(escape_.tries, "escape_tries", 4, ParameterType::Static);
      param(escape_.rest, "escape_rest", 10.0, ParameterType::Static);
      param(courtesy_.crowd, "crowd", 0.0, ParameterType::Static);  // stand aside for so many people at once, 0: never
      param(courtesy_.accept, "crowd_accept", 0.3, ParameterType::Static);
      param(courtesy_.patience, "crowd_patience", 30.0, ParameterType::Static);
      param(lane_.ahead, "corridor_ahead", 0.0, ParameterType::Static);  // pass people in a corridor from this far on, 0: never
      param(lane_.person, "corridor_person_gap", 0.30, ParameterType::Static);
      param(lane_.wall, "corridor_wall_gap", 0.10, ParameterType::Static);
      param(lane_.standoff, "corridor_standoff", 1.2, ParameterType::Static);
      param(joint_, "joint_scenarios", true, ParameterType::Static);  // false: mean and covariance only
      pub_ = rclcpp::create_publisher<Decision>(node, "/social/decision", 1);
      RCLCPP_INFO(logger_, "Predictive social critic (V3 geometry, V4 probabilities), 3.5 s, separation %.2f m", cfg_.radius);
    }
    if (!(weight_ >= 0 && std::isfinite(weight_) && proximity_ >= 0 && std::isfinite(proximity_) && max_age_ > 0 && max_age_ < 1.2 &&
      cfg_.valid() && escape_.valid() && courtesy_.valid() && lane_.valid())) {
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
    const auto now = clock_->now();
    const double age = g ? (now - rclcpp::Time(
        g->header.stamp, clock_->get_clock_type())).seconds() : -1.;
    if (age < 0 || age > max_age_) {
      memory_ = {};
      memory4_ = {};
      stuck_ = {};  // blind: never on a way out
      aside_ = {};
      report(now, g.get(), age, {}, "BASE", 0.);
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 3000, "Social grid unavailable, using base critics only");
      return;
    }
    const auto & traj = data.trajectories;
    const size_t steps = traj.x.shape(1);
    size_t used = 0;
    const double limit = social_grid::horizon(*g) + 1.e-6;
    while (used < steps && age + (used + 1) * data.model_dt <= limit) {++used;}
    if (!used || !(data.model_dt > 0.) || !traj.x.shape(0)) {return;}
    v3::Reference ref;
    std::vector<v3::Person> people;
    v4::Plan social;
    std::vector<v4::Zone> zones;
    risk::Crowd crowd;
    escape::Result way;
    const bool probabilistic = predictive_ && v4::available(*g);
    bool joint = false, risky = false;
    const auto & pose = data.state.pose;
    const int64_t pose_stamp = rclcpp::Time(pose.header.stamp).nanoseconds();
    const bool again = cycle_.risky && cycle_.grid == g && cycle_.pose == pose_stamp && std::abs(now.seconds()-cycle_.now) < 0.04 &&
      cycle_.x == pose.pose.position.x && cycle_.y == pose.pose.position.y && cycle_.vx == data.state.speed.linear.x;
    if (again) {
      ref = cycle_.ref;
      joint = cycle_.joint;
      risky = cycle_.risky;
    } else if (predictive_) {
      const auto [path, start] = route_ahead(data);
      const auto & v = data.state.speed.linear;
      const double speed = std::hypot(v.x, v.y), stamp = rclcpp::Time(g->header.stamp).seconds();
      auto free = [this](const auto & r) {return clear(r);};
      if (probabilistic) {
        const auto persons = v4::read(*g, age, joint_, cfg_);
        joint = std::any_of(persons.begin(), persons.end(), [](const auto & p) {return !p.futures.empty();});
        // Risk needs the scenarios of everybody: one person without them would not be seen at all.
        risky = risk_ && std::all_of(persons.begin(), persons.end(), [](const auto & p) {return !p.futures.empty();});
        social = risky ? risk::plan(path, v.x < 0. ? -speed : speed, persons, cfg_, stamp, memory4_, free, start) :
          v4::plan(path, speed, persons, cfg_, stamp, memory4_, free, start);
        ref = social.ref;
        way = pass_in_corridor(data, path, persons, now.seconds());
        if (risky) {
          if (!way.moving) {way = give_way(data, path, start, social, persons, now.seconds());}
          if (way.moving) {stuck_ = {};} else {way = leave_deadlock(data, path, start, persons, now.seconds());}
        } else {
          stuck_ = {};
          aside_ = {};
        }
        if (way.moving) {ref = way.ref;}
        if (risky) {crowd = risk::crowd(ref, persons, cfg_);} else {zones = v4::zones(ref, persons, cfg_);}
      } else if (way = pass_in_corridor(data, path, {}, now.seconds()); risk_ || way.moving) {  // nobody in view
        aside_ = {};
        if (way.moving) {stuck_ = {};} else {way = leave_deadlock(data, path, start, {}, now.seconds());}
        if (way.moving) {ref = way.ref;}  // the way may still be blocked
        risky = risk_;
      } else {
        people = v3::hypotheses(*g, age, cfg_.veto);
        ref = v3::plan(path, speed, people, cfg_, stamp, memory_, free, start);
      }
    }
    if (risk_ && !again) {
      cycle_ = {now.seconds(), pose.pose.position.x, pose.pose.position.y, data.state.speed.linear.x, pose_stamp, g,
        ref, social, std::move(crowd), way, joint, risky};
    }
    const auto & around = risk_ ? cycle_.crowd : crowd;
    const bool on_grid = !(ref.active && (ref.squeeze || joint || ref.escape));  // otherwise its cells would not count
    float low = std::numeric_limits<float>::infinity(), high = 0.f;
    for (size_t b = 0; b < traj.x.shape(0); ++b) {
      float cost = 0.f, peak = 0.f;
      for (size_t s = 0; s < used && on_grid; ++s) {
        const float cell = social_grid::sample(
          *g, traj.x(b, s), traj.y(b, s), age + (s + 1) * data.model_dt);
        cost += cell;
        peak = std::max(peak, cell);
      }
      cost /= used;
      if (ref.active) {
        auto sample = [&](double t) {
            const size_t s = std::clamp<size_t>(std::lround(t/data.model_dt), 1, steps)-1;
            return v3::Point{traj.x(b, s), traj.y(b, s)};
          };
        // The grid spans 0.45 m around everyone and would veto a deliberate close pass.
        // penalty() still scores every person, at full separation unless they stand still.
        const double duration = steps*data.model_dt;
        // It also draws one ellipse per person, which closes a gap between two ways somebody may go:
        // with joint scenarios penalty() alone judges the distance.
        cost = (on_grid ? cost + peak : 0.f) + (risky ?
          risk::penalty(ref, around, cfg_, duration, sample, proximity_) : probabilistic || way.moving ?
          v4::penalty(ref, zones, duration, sample, proximity_) : v3::penalty(ref, people, cfg_, duration, sample));
        if (ref.face > 0.) {  // the camera must keep looking down the corridor
          const double yaw = std::atan2(ref.direction[0].y, ref.direction[0].x);
          double away = 0.;
          for (size_t s = 0; s < used; s += 5) {away += std::abs(std::remainder(traj.yaws(b, s)-yaw, 2.*M_PI));}
          cost += ref.face*away/((used+4)/5);
        }
      }
      data.costs(b) += static_cast<float>(weight_) * cost;
      low = std::min(cost, low);
      high = std::max(cost, high);
    }
    if (again) {return;}  // one decision per cycle
    report(now, g.get(), age, ref, people.empty() && zones.empty() && !social.nominal.id && !ref.escape ? "GRID" : ref.action(),
      weight_*(high-low), probabilistic ? &social : nullptr, &way);
    if (!reported_ && high > low + 1.e-5f) {
      RCLCPP_INFO(logger_, "SocialGridCritic active, weighted spread %.6f", weight_ * (high-low));
      reported_ = true;
    }
  }
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::SocialGridCritic, mppi::critics::CriticFunction)
