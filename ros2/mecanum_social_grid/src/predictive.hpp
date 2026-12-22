#pragma once

#include <array>
#include <limits>
#include <vector>
#include "grid.hpp"

namespace social_grid::v3
{
// Only the social references extend beyond MPPI. Never extrapolate the robot
// beyond the end of its transformed, pruned path.
constexpr int steps = 35;
constexpr double dt = 0.1;
struct Point
{
  double x = 0., y = 0.;
  Point operator+(Point p) const {return {x+p.x, y+p.y};}
  Point operator-(Point p) const {return {x-p.x, y-p.y};}
  Point operator*(double s) const {return {x*s, y*s};}
  double dot(Point p) const {return x*p.x + y*p.y;}
  double squared() const {return dot(*this);}
  Point left() const {return {-y, x};}
};
using Curve = std::array<Point, steps + 1>;

struct Config
{
  double cruise = 0.48, lateral = 0., radius = 0.65, decel = 0.30;
  bool valid() const
  {
    return cruise > 0 && cruise <= 2 && lateral >= 0 && lateral <= 1 &&
           radius >= 0.2 && radius <= 2 && decel >= 0.05 && decel <= 2;
  }
};

struct Person
{
  uint64_t id;
  bool neural;
  int last;
  Curve xy{};
};

inline std::vector<Person> hypotheses(const Grid & g, double age)
{
  std::vector<Person> people;
  if (g.step_ns != 100000000u || !(age >= 0. && age <= 0.6)) {return people;}
  people.reserve(2 * g.forecasts.size());
  for (const auto & f : g.forecasts) {
    const Point v{f.vx, f.vy};
    auto finite = [](float x) {return std::isfinite(x);};
    if (!f.id || !(v.squared() <= 9.01) ||
      !std::all_of(f.x.begin(), f.x.end(), finite) ||
      !std::all_of(f.y.begin(), f.y.end(), finite)) {continue;}
    Person cv{f.id, false, steps};
    Person nn{f.id, true, static_cast<int>(std::floor((1.2-age)/dt + 1.e-6))};
    for (int k = 0; k <= steps; ++k) {
      const double t = age + k*dt;
      cv.xy[k] = Point{f.x[0], f.y[0]} + v*t;
      if (k <= nn.last) {
        const double u = std::min(t/dt, 12.);
        const int i = std::min(11, static_cast<int>(u));
        const Point a{f.x[i], f.y[i]}, b{f.x[i+1], f.y[i+1]};
        nn.xy[k] = a + (b-a)*(u-i);
      }
    }
    people.push_back(cv);
    people.push_back(nn);
  }
  return people;
}

struct Conflict
{
  uint64_t id = 0;
  bool neural = false;
  double ttc = -1., tcpa = -1., distance = std::numeric_limits<double>::infinity();
};

// Interpolate relative motion on each segment, including crossings between samples.
// All reported times are relative to controller time, not camera time.
inline Conflict closest(const Curve & robot, const Person & p, double radius)
{
  Conflict c;
  c.id = p.id;
  c.neural = p.neural;
  Point a = p.xy[0] - robot[0];
  double best = a.squared();
  c.tcpa = 0;
  if (best <= radius*radius) {c.ttc = 0.;}
  for (int i = 1; i <= p.last; ++i) {
    const Point b = p.xy[i] - robot[i], d = b-a;
    const double dd = d.squared();
    if (dd > 1.e-14) {
      const double u = std::clamp(-a.dot(d)/dd, 0., 1.);
      const double dist = (a+d*u).squared();
      if (dist < best) {
        best = dist;
        c.tcpa = (i-1+u)*dt;
      }
      if (c.ttc < 0 && dist <= radius*radius) {
        const double proj = -a.dot(d)/dd;
        const double offset = std::sqrt(std::max(0., (radius*radius-(a+d*proj).squared())/dd));
        c.ttc = (i-1+std::clamp(proj-offset, 0., 1.))*dt;
      }
    }
    a = b;
  }
  c.distance = std::sqrt(best);
  return c;
}

inline Conflict risk(const Curve & robot, const std::vector<Person> & people, double radius)
{
  Conflict worst;
  for (const auto & p : people) {
    auto c = closest(robot, p, radius);
    // A person already within the buffer and separating cannot be helped by
    // delaying entry. Keep normal grid scoring for the immediate proximity.
    if (c.tcpa == 0. && (p.xy[1]-robot[1]).squared() > c.distance*c.distance + 1.e-5) {
      continue;
    }
    if (c.distance < worst.distance) {worst = c;}
  }
  return worst;
}

struct Reference
{
  Curve xy{}, direction{};
  double speed = 0., offset = 0.;
  Conflict nominal;
  bool active = false;
  const char * action() const
  {
    if (!active) {return "KEEP";}
    if (offset != 0.) {return offset > 0 ? "LEFT" : "RIGHT";}
    return speed > 0. ? "YIELD" : "STOP";
  }
};

// Each trial follows arc length, starting at MPPI's current pose and speed.
inline Reference trial(
  const std::vector<Point> & path, double speed, double target, double side, const Config & cfg)
{
  Reference ref;
  ref.speed = target;
  ref.offset = side;
  Point pos = path.front(), forward{1., 0.};
  size_t j = 1;
  for (int i = 0; i <= steps; ++i) {
    const double next = speed + std::clamp(target-speed, -cfg.decel*dt, cfg.decel*dt);
    double ds = i ? (speed+next)*dt/2 : 0.;
    if (i) {speed = next;}
    while (j < path.size()) {
      const Point segment = path[j]-pos;
      const double length = std::sqrt(segment.squared());
      if (length > 1.e-6) {
        forward = segment*(1./length);
        if (ds < length) {
          pos = pos + forward*ds;
          break;
        }
        ds -= length;
      }
      pos = path[j++];
    }
    ref.direction[i] = forward;
    ref.xy[i] = pos + forward.left()*std::clamp(side, -cfg.lateral*i*dt, cfg.lateral*i*dt);
  }
  return ref;
}

struct Memory
{
  uint64_t id = 0;
  double last_conflict = -1., side = 0., last_side = -1.;
};

template<class Clear>
Reference plan(
  const std::vector<Point> & path, double speed, const std::vector<Person> & people,
  const Config & cfg, double stamp, Memory & memory, Clear clear)
{
  if (path.size() < 2 || people.empty() || !std::isfinite(speed)) {
    memory = {};
    return {};
  }
  speed = std::clamp(speed, 0., cfg.cruise);
  auto keep = trial(path, speed, cfg.cruise, 0., cfg);
  auto c = risk(keep.xy, people, cfg.radius);
  keep.nominal = c;
  const bool recent = c.id && c.id == memory.id && stamp >= memory.last_conflict &&
    stamp - memory.last_conflict < 0.35;
  if (!c.id || (c.ttc < 0. && !(recent && c.distance < cfg.radius+0.08))) {
    memory = {};
    return keep;
  }
  const double last = c.ttc >= 0 ? stamp : memory.last_conflict;
  const double margin = cfg.radius + 0.08;
  const bool hold_side = recent && memory.side && stamp-memory.last_side < 0.35;
  // Fastest comfortable yield first. When there is no feasible yielding
  // speed, prefer a stop to trying to race a crossing pedestrian.
  auto choice = trial(path, speed, 0., 0., cfg);
  for (int n = 19; n > 0; --n) {
    auto candidate = trial(path, speed, cfg.cruise*n/20., 0., cfg);
    if (risk(candidate.xy, people, margin).distance >= margin) {
      choice = candidate;
      break;
    }
  }
  // Only consider a lateral preference for Omni, when the alternative is a
  // near-stop. Never switch directly between sides on successive observations.
  if (cfg.lateral > 0. && (choice.speed <= cfg.cruise*0.25 || hold_side)) {
    for (double sign : {1., -1.}) {
      if (hold_side && memory.side*sign < 0.) {continue;}
      const double side = sign*std::min(0.50, cfg.lateral*steps*dt);
      auto candidate = trial(path, speed, cfg.cruise*0.65, side, cfg);
      if (risk(candidate.xy, people, margin).distance >= margin && clear(candidate)) {
        choice = candidate;
        break;
      }
    }
  }
  memory = {c.id, last, choice.offset != 0 ? choice.offset : (hold_side ? memory.side : 0.),
    choice.offset != 0 ? stamp : memory.last_side};
  choice.active = true;
  choice.nominal = c;
  return choice;
}

// Compare each actual rollout with the selected reference. Beyond its final
// sample carry the rollout's position error along the reference, without
// pretending MPPI produced controls there. Long-range CV risk has lower gain.
template<class Sample>
double penalty(
  const Reference & ref, const std::vector<Person> & people, const Config & cfg,
  double duration, Sample sample)
{
  if (!ref.active || !(duration > 0.)) {return 0.;}
  Curve rollout;
  rollout[0] = ref.xy[0];
  Point error;
  double excess = 0., lateral = 0., count = 0., braking = 0.;
  Point previous_error;
  // For distant conflicts, discourage braking much harder than the reference.
  // Leave emergency, stopped and already close cases unconstrained.
  const bool gradual = ref.nominal.ttc > 1.2 && ref.speed > 0. && ref.offset == 0.;
  for (int i = 1; i <= steps; ++i) {
    if (i*dt <= duration + 1.e-6) {
      error = sample(i*dt) - ref.xy[i];
      const double ahead = error.dot(ref.direction[i]);
      excess += std::max(0., ahead);
      if (gradual && i <= 6) {
        const double shortfall = (previous_error-error).dot(ref.direction[i])/dt;
        braking += std::max(0., shortfall-0.04);
      }
      previous_error = error;
      if (ref.offset != 0.) {lateral += std::abs(error.dot(ref.direction[i].left()));}
      ++count;
    }
    rollout[i] = ref.xy[i] + error;
  }
  double peak = 0.;
  for (const auto & p : people) {
    for (int i = 1; i <= p.last; ++i) {
      const double d2 = (rollout[i]-p.xy[i]).squared();
      const double confidence = p.neural ? 1. : 1.-0.4*i/steps;
      peak = std::max(peak, confidence*(1.-d2/(cfg.radius*cfg.radius)));
    }
  }
  // At the default weight the progress penalty beats PathFollow's 12/m
  // incentive for an early crossing. Other Nav2 critic costs remain intact.
  return (6.*excess + 8.*lateral)/std::max(1., count) + 2.*peak + 0.8*braking;
}
}  // namespace social_grid::v3
