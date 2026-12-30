#pragma once

#include <algorithm>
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
  double cruise = 0.48, lateral = 0., radius = 0.65, decel = 0.30, passing = 0.45;
  bool veto = true;  // ablation E3, see hypotheses()
  // V4 planner only. A conflict within near seconds is acted on at once, with everything up to a stop.
  // A later one only shapes the plan: it needs the chance far_enter for far_confirm seconds and never
  // slows the robot below far_speed of its cruise speed. The defaults treat all 3.5 s as near.
  double near = 3.5, far_enter = 0.20, far_confirm = 0., far_speed = 0.;
  // V4 planner: start reacting at the chance enter of coming into somebody's personal zone. A manoeuvre is good
  // enough below accept.
  double enter = 0.20, accept = 0.15;
  // Joint scenarios: standard deviation of a person's position around one scenario, now and its growth per second.
  double error = 0.05, error_growth = 0.06;
  // risk.hpp only. Harm of a meeting, 0 to 1: `comfort` for entering the personal zone, the rest for coming closer than
  // `body` (centre to centre), where a contact at rest counts `calm` and one at `fast` m/s counts 1.
  // still: share of that when the robot already stands.
  double body = 0.45, comfort = 0.25, calm = 0.4, fast = 1.4, still = 0.4;
  double agility = 0.75;    // share of the lateral limit that the robot reaches in a dodge
  double follow = 8.;       // MPPI cost per metre beside the plan
  // The worst share near_tail of the scenarios decides within near seconds, the share far_tail (1: all of them, the mean)
  // later, where harm also fades per second. averse: weight of the worst scenarios against the mean in the MPPI cost.
  double near_tail = 0.25, far_tail = 1.0, fade = 0.3, averse = 0.5;
  double near_harm = 0.3, far_harm = 0.2;  // keep going below these, near and far
  // Share of the far harm that a change of plan after near seconds may still avoid, in each scenario by its own best way.
  // 0: the plan of now is followed to the end whatever people do.
  double recourse = 0.6;
  // Price of harm against stepping aside (per metre), slowing down, and changing the plan.
  double hit = 6., aside = 0.5, slow = 0.5, change = 0.4;
  double back = 0.10;       // speed of a step back, m/s, 0 for never
  double together = 1.5;    // two people this close who stay close are a group, 0 for never
  int near_steps() const {return std::min(steps, static_cast<int>(std::lround(near/dt)));}
  bool valid() const
  {
    return cruise > 0 && cruise <= 2 && lateral >= 0 && lateral <= 1 &&
           radius >= 0.2 && radius <= 2 && decel >= 0.05 && decel <= 2 &&
           passing >= 0.40 && passing <= 2 && near >= 0.5 && near <= 3.5 &&
           enter >= 0.05 && enter <= far_enter && far_enter < 1 && accept > 0 && accept <= enter &&
           error >= 0.01 && error <= 1 && error_growth >= 0 && error_growth <= 1 && far_confirm >= 0 && far_confirm <= 2 &&
           far_speed >= 0 && far_speed <= 1 && body >= 0.2 && body <= radius && comfort >= 0 && comfort <= 1 &&
           calm > 0 && calm <= 1 && fast > 0 && still > 0 && still <= 1 && agility > 0.2 && agility <= 1 && follow >= 0 && near_tail > 0 && near_tail <= 1 && far_tail > 0 && far_tail <= 1 &&
           fade >= 0 && averse >= 0 && averse <= 1 && hit >= 0 && aside >= 0 && slow >= 0 && change >= 0 &&
           near_harm > 0 && near_harm < 1 && far_harm > 0 && far_harm < 1 && recourse >= 0 && recourse <= 1 &&
           back >= 0 && back <= 0.15 && together >= 0 && together <= 3;
  }
};

struct Person
{
  uint64_t id;
  bool neural;
  int last;
  Curve xy{};
  bool standing = false;
  // Straight line only: beyond sample doubt_from it counts where the model's continuation is near too.
  int doubt_from = steps + 1;
  Curve model{};
};

inline double segment_squared(Point a, Point b)
{
  const Point d = b-a;
  const double dd = d.squared();
  return (dd > 1.e-14 ? a+d*std::clamp(-a.dot(d)/dd, 0., 1.) : a).squared();
}

// The model overrules sample i of the straight line, for a robot moving between two points.
// Its continuation gets less certain with time, so the clearance it must show grows by 0.3 m/s.
inline bool overruled(const Person & p, int i, Point robot0, Point robot1, double radius)
{
  if (i <= p.doubt_from) {return false;}
  const double clearance = radius + 0.3*(i-p.doubt_from)*dt;
  return segment_squared(p.model[i-1]-robot0, p.model[i]-robot1) > clearance*clearance;
}

// Two hypotheses per person: the model up to 1.2 s and a straight line up to 3.5 s. With veto,
// a model that clearly shows a walking person turning limits the straight line beyond 1.2 s.
// It never adds a conflict. A still, slow or missing model output changes nothing.
inline std::vector<Person> hypotheses(const Grid & g, double age, bool veto = false)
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
    cv.standing = nn.standing = v.squared() < 0.15*0.15;
    const Point end{f.x[12], f.y[12]}, w = (end - Point{f.x[8], f.y[8]})*(1./(4*dt));
    if (veto && !cv.standing && w.squared() >= 0.25*v.squared()) {
      for (int k = 0; k <= steps; ++k) {
        cv.model[k] = k <= nn.last ? nn.xy[k] : end + w*(age + k*dt - 12*dt);
      }
      if ((cv.model[steps]-cv.xy[steps]).squared() > 0.65*0.65) {cv.doubt_from = nn.last;}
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
    if (dd > 1.e-14 && !overruled(p, i, robot[i-1], robot[i], radius)) {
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

// A person already within the buffer and separating cannot be helped by delaying entry.
inline bool separating(const Curve & robot, const Person & p, const Conflict & c)
{
  return c.tcpa == 0. && (p.xy[1]-robot[1]).squared() > c.distance*c.distance + 1.e-5;
}

inline bool fits(
  const Curve & robot, const std::vector<Person> & people, double moving, double standing)
{
  return std::all_of(people.begin(), people.end(), [&](const auto & p) {
      const double margin = p.standing ? standing : moving;
      const auto c = closest(robot, p, margin);
      return c.distance >= margin || separating(robot, p, c);
    });
}

inline Conflict risk(const Curve & robot, const std::vector<Person> & people, double radius)
{
  Conflict worst;
  for (const auto & p : people) {
    auto c = closest(robot, p, radius);
    // Keep normal grid scoring for the immediate proximity.
    if (separating(robot, p, c)) {continue;}
    if (c.distance < worst.distance) {worst = c;}
  }
  return worst;
}

struct Reference
{
  Curve xy{}, direction{};
  double speed = 0., offset = 0.;
  bool passing = false;  // going around someone: keep up with this reference
  bool squeeze = false;  // standing people may be passed at the reduced separation
  Conflict nominal;
  bool active = false;
  bool escape = false;  // out of a deadlock, see escape.hpp: follow it in every direction
  double face = 0.;  // cost per radian of not looking along direction, see lane.hpp
  const char * name = nullptr;
  const char * action() const
  {
    if (name) {return name;}
    if (!active) {return "KEEP";}
    if (offset != 0.) {return offset > 0 ? "LEFT" : "RIGHT";}
    return speed > 0. ? "YIELD" : "STOP";
  }
};

// Each trial follows arc length, starting at MPPI's current pose and speed.
// start and side are signed offsets to the left of the route. A robot that already
// left the route returns to it gradually instead of turning straight across it.
inline Reference trial(
  const std::vector<Point> & path, double speed, double target, double side, const Config & cfg,
  double start = 0.)
{
  const double rate = std::max(cfg.lateral, 0.15);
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
    ref.xy[i] = pos + forward.left()*(start + std::clamp(side-start, -rate*i*dt, rate*i*dt));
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
  const Config & cfg, double stamp, Memory & memory, Clear clear, double start = 0.)
{
  if (path.size() < 2 || people.empty() || !std::isfinite(speed)) {
    memory = {};
    return {};
  }
  speed = std::clamp(speed, 0., cfg.cruise);
  auto keep = trial(path, speed, cfg.cruise, 0., cfg, start);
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
  auto choice = trial(path, speed, 0., 0., cfg, start);
  for (int n = 19; n > 0; --n) {
    auto candidate = trial(path, speed, cfg.cruise*n/20., 0., cfg, start);
    if (risk(candidate.xy, people, margin).distance >= margin) {
      choice = candidate;
      break;
    }
  }
  // When the alternative is a near-stop, Omni may go around. A person who stays put
  // never clears the route, so waiting would freeze the robot: go past them slowly at
  // a reduced separation once no wider pass fits. DiffDrive can only do so on the route.
  const bool standing = std::any_of(people.begin(), people.end(), [&](const auto & p) {
      return p.id == c.id && p.standing;
    });
  if (choice.speed <= cfg.cruise*0.25 || hold_side || standing) {
    struct Pass {double side, speed, margin;};
    std::vector<Pass> passes;
    if (cfg.lateral > 0.) {
      passes = {{0.30, 0.65, margin}, {0.50, 0.65, margin}, {0.80, 0.65, margin}, {0.80, 0.30, margin}};
    }
    if (standing) {
      for (double side : {0., 0.15, 0.30, 0.50}) {
        if (side == 0. || cfg.lateral > 0.) {passes.push_back({side, 0.45, std::min(margin, cfg.passing)});}
      }
    }
    // Start with the side the robot is already on. Never switch directly between
    // sides on successive observations.
    double nearer = 1.;
    for (const auto & p : people) {
      if (p.id == c.id && (keep.xy[0]-p.xy[0]).dot(keep.direction[0].left()) < 0.) {nearer = -1.;}
    }
    bool found = false;
    for (const auto & pass : passes) {
      for (double sign : {nearer, -nearer}) {
        if (found || (pass.side > 0. && hold_side && memory.side*sign < 0.)) {continue;}
        // An offset the robot already has does not need to be travelled again.
        const double side = sign*std::min(
          pass.side, cfg.lateral*steps*dt + std::max(0., start*sign));
        auto candidate = trial(path, speed, cfg.cruise*pass.speed, side, cfg, start);
        // A slow candidate may fit only because it does not reach the person in time.
        // Standing people do not move, so the whole offset route must clear them.
        const auto line = trial(path, cfg.cruise, cfg.cruise, side, cfg, side);
        if (fits(candidate.xy, people, margin, pass.margin) &&
          fits(line.xy, people, 0., pass.margin) && clear(candidate))
        {
          choice = candidate;
          choice.passing = true;
          choice.squeeze = pass.margin < margin;
          found = true;
        }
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
      // Yielding only limits progress. Passing must also not fall behind, or it stalls.
      excess += ref.passing ? std::abs(ahead) : std::max(0., ahead);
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
    const double radius = ref.squeeze && p.standing ? cfg.passing : cfg.radius;
    for (int i = 1; i <= p.last; ++i) {
      if (overruled(p, i, rollout[i], rollout[i], radius)) {continue;}
      const double d2 = (rollout[i]-p.xy[i]).squared();
      const double confidence = p.neural ? 1. : 1.-0.4*i/steps;
      peak = std::max(peak, confidence*(1.-d2/(radius*radius)));
    }
  }
  // At the default weight the progress penalty beats PathFollow's 12/m
  // incentive for an early crossing. Other Nav2 critic costs remain intact.
  return (6.*excess + 8.*lateral)/std::max(1., count) + 2.*peak + 0.8*braking;
}
}  // namespace social_grid::v3
