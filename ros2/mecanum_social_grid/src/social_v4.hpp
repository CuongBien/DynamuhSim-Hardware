#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include "predictive.hpp"

// V4 keeps V3's route references and replaces its geometry with probabilities. Every person is one
// forecast with a calibrated covariance (five network channels) instead of two competing guesses.
namespace social_grid::v4
{
using v3::Config;
using v3::Curve;
using v3::Point;
using v3::Reference;
using v3::dt;
using v3::steps;

constexpr double enter = 0.20;   // start reacting at this chance of entering the personal zone
constexpr double leave = 0.12;   // and stop reacting to the same person below this one
constexpr double accept = 0.15;  // a manoeuvre is good enough below this chance
constexpr double unsure = 0.05;  // |P(left)-0.5| below this: keep right, like people in a corridor
constexpr double persist = 0.15;  // for this long, s: one noisy observation must not turn the robot
constexpr double revealed = 0.85;  // until a walking person shows a side this clearly, only
constexpr double hint = 0.10;      // step aside this far, metres, a larger lean cannot be undone in time,
constexpr double creep = 0.12;     // at this part of the cruise speed,
constexpr double patience = 1.5;   // unless they reach the personal zone within this time, s

struct Spread
{
  double xx = 0., xy = 0., yy = 0.;
  double along(Point u) const {return xx*u.x*u.x + 2.*xy*u.x*u.y + yy*u.y*u.y;}
};

struct Person
{
  uint64_t id = 0;
  Curve xy{};
  std::array<Spread, steps + 1> spread{};
  Point v;
  bool standing = false;
};

inline bool available(const Grid & g)
{
  return std::any_of(g.forecasts.begin(), g.forecasts.end(),
      [](const auto & f) {return !f.mean_x.empty();});
}

inline std::vector<Person> read(const Grid & g, double age)
{
  std::vector<Person> people;
  if (!(age >= 0. && age <= 0.6)) {return people;}
  for (const auto & f : g.forecasts) {
    const size_t n = f.mean_x.size();
    if (!f.id || n < 2 || f.mean_y.size() != n || f.cov_xx.size() != n ||
      f.cov_xy.size() != n || f.cov_yy.size() != n) {continue;}
    Person p;
    p.id = f.id;
    p.v = {f.vx, f.vy};
    p.standing = f.standing;
    bool valid = p.v.squared() <= 9.01;
    for (int k = 0; k <= steps && valid; ++k) {
      const double u = std::min((age + k*dt)/dt, n - 1.);
      const size_t i = std::min(n - 2, static_cast<size_t>(u));
      const double w = u - i;
      auto mix = [&](const auto & a) {return a[i]*(1.-w) + a[i+1]*w;};
      p.xy[k] = {mix(f.mean_x), mix(f.mean_y)};
      auto & s = p.spread[k];
      s = {mix(f.cov_xx), mix(f.cov_xy), mix(f.cov_yy)};
      valid = std::isfinite(p.xy[k].squared()) && s.xx > 0. && s.yy > 0. && s.xx*s.yy > s.xy*s.xy;
    }
    if (valid) {people.push_back(p);}
  }
  return people;
}

inline double normal(double z) {return 0.5*std::erfc(-z/std::sqrt(2.));}

// Chance that someone whose mean offset is d and covariance s is within radius. The disc is
// treated as a box along and across d, which is slightly pessimistic.
inline double inside(Point d, const Spread & s, double radius)
{
  const double distance = std::sqrt(d.squared());
  const Point n = distance > 1.e-6 ? d*(1./distance) : Point{1., 0.};
  const double sn = std::sqrt(s.along(n)), st = std::sqrt(s.along(n.left()));
  return (normal((radius-distance)/sn) - normal((-radius-distance)/sn)) *
         std::erf(radius/(std::sqrt(2.)*st));
}

struct Conflict
{
  uint64_t id = 0;
  double probability = 0., ttc = -1., tcpa = -1.;
  double distance = std::numeric_limits<double>::infinity();
  int closest = 0;
};

inline Conflict conflict(
  const Curve & robot, const Person & p, double radius, int until = steps, double alarm = enter)
{
  Conflict c;
  c.id = p.id;
  double first = 0., second = 0.;
  for (int i = 0; i <= until; ++i) {
    const Point d = p.xy[i] - robot[i];
    const double distance = std::sqrt(d.squared());
    if (distance < c.distance) {c.distance = distance; c.tcpa = i*dt; c.closest = i;}
    double chance = inside(d, p.spread[i], radius);
    if (i) {  // also halfway, two people closing at 2 m/s move 0.2 m per sample
      const Point half = (d + p.xy[i-1] - robot[i-1])*0.5;
      chance = std::max(chance, inside(half, p.spread[i], radius));
    }
    if (i == 0) {first = chance;}
    if (i == 2) {second = chance;}
    if (chance > c.probability) {c.probability = chance;}
    if (c.ttc < 0. && chance >= alarm) {c.ttc = i*dt;}
  }
  // Already close and moving apart: nothing left to decide, the grid keeps the distance.
  if (c.closest == 0 && c.probability <= first + 1.e-6 && second < first) {c.probability = 0.;}
  return c;
}

inline double radius_for(const Person & p, const Config & cfg, bool squeeze)
{
  return squeeze && p.standing ? cfg.passing : cfg.radius;
}

inline Conflict worst(
  const Curve & robot, const std::vector<Person> & people, const Config & cfg, bool squeeze = false,
  int until = steps)
{
  Conflict result;
  for (const auto & p : people) {
    const auto c = conflict(robot, p, radius_for(p, cfg, squeeze), until, enter*cfg.caution);
    if (!result.id || c.probability > result.probability) {result = c;}
  }
  return result;
}

struct Memory
{
  uint64_t id = 0;
  double last_conflict = -1., last_side = -1., side = 0., offset = 0., doubt = -1.;
  uint64_t expected = 0;  // later conflict that is not acted on yet, seen since
  double since = -1.;
};

struct Plan
{
  Reference ref;
  Conflict nominal;
  double left = -1.;  // chance that the person ends up on the robot's left
  bool immediate = true;  // decided on the near forecast, otherwise planning ahead
};

template<class Clear>
Plan plan(
  const std::vector<Point> & path, double speed, const std::vector<Person> & people,
  const Config & cfg, double stamp, Memory & memory, Clear clear, double start = 0.)
{
  Plan result;
  if (path.size() < 2 || people.empty() || !std::isfinite(speed)) {
    memory = {};
    return result;
  }
  speed = std::clamp(speed, 0., cfg.cruise);
  result.ref = v3::trial(path, speed, cfg.cruise, 0., cfg, start);
  const auto & keep = result.ref;
  const double enter = v4::enter*cfg.caution, leave = v4::leave*cfg.caution, accept = v4::accept*cfg.caution;
  auto known = [&](uint64_t id) {
      return id == memory.id && stamp >= memory.last_conflict && stamp - memory.last_conflict < 0.6;
    };
  auto c = worst(keep.xy, people, cfg);
  // The near forecast decides what to do now. Whoever is close comes before a likelier conflict later on.
  const auto soon = worst(keep.xy, people, cfg, false, cfg.near_steps());
  result.immediate = soon.probability >= (known(soon.id) ? leave : enter);
  if (result.immediate && soon.id != c.id) {
    c = conflict(keep.xy, *std::find_if(people.begin(), people.end(),
        [&](const auto & p) {return p.id == soon.id;}), cfg.radius, steps, enter);
  }
  const bool recent = known(c.id);
  result.nominal = c;
  // The far forecast is less certain, so it must be clearer and last before it changes the plan.
  if (!result.immediate) {
    if (c.probability < cfg.far_enter*cfg.caution - (recent ? enter-leave : 0.)) {
      if (!recent) {memory = {};}
      return result;
    }
    if (!recent) {
      const double since = memory.expected == c.id && stamp >= memory.since ? memory.since : stamp;
      if (stamp-since < cfg.far_confirm - 1.e-6) {
        memory = {};
        memory.expected = c.id;
        memory.since = since;
        return result;
      }
    }
  }
  const double floor = result.immediate ? 0. : cfg.far_speed;
  const auto & person = *std::find_if(people.begin(), people.end(),
      [&](const auto & p) {return p.id == c.id;});

  // Which side will the person take? Compare the forecast at the meeting point with the
  // robot's own line, in units of its uncertainty across the route.
  // Hold the offset already taken: returning to the route would forget the side just chosen.
  const auto hold = v3::trial(path, speed, cfg.cruise, start, cfg, start);
  const int m = conflict(hold.xy, person, cfg.radius).closest;
  const Point across = keep.direction[m].left();
  const double lateral = (person.xy[m]-hold.xy[m]).dot(across);
  result.left = normal(lateral/std::sqrt(person.spread[m].along(across)));
  // The same relative to the middle of the route: what the person intends, wherever the robot is.
  const auto middle = v3::trial(path, speed, cfg.cruise, 0., cfg, 0.);
  const double intention = normal((person.xy[m]-middle.xy[m]).dot(across) /
      std::sqrt(person.spread[m].along(across)));
  double side = result.left > 0.5 ? -1. : 1.;
  if (std::abs(result.left-0.5) < unsure) {side = -1.;}
  const bool committed = recent && memory.side != 0. && stamp-memory.last_side < 0.6;
  bool contradicted = false, doubtful = false;
  if (committed) {
    auto toward = [&](double left) {return (memory.side > 0. ? left : 1.-left) > cfg.swap;};
    contradicted = toward(result.left);
    doubtful = contradicted || (!person.standing && toward(intention));
    side = memory.side;
    if (!doubtful) {memory.doubt = -1.;} else if (memory.doubt < 0.) {memory.doubt = stamp;}
    if (doubtful && stamp-memory.doubt < persist) {contradicted = doubtful = false;}
  }

  // Slowing down solves a crossing. It does not solve a meeting, where both are in the way.
  const Point forward = keep.direction[m];
  const double along = person.v.dot(forward);
  const bool meeting = person.standing || along < -0.7*std::abs(person.v.dot(forward.left()));
  // Like people do: lean to one side and slow down, then commit once the other has chosen.
  const bool waiting = meeting && !person.standing && c.ttc > patience &&
    std::abs(intention-0.5) < revealed-0.5;
  auto choice = v3::trial(path, speed, cfg.cruise*floor, 0., cfg, start);
  bool found = false;
  auto slow_down = [&](double lowest) {
      lowest = std::max(lowest, cfg.cruise*floor);
      for (int n = 19; n > 0 && !found; --n) {
        if (cfg.cruise*n/20. < lowest) {break;}
        auto candidate = v3::trial(path, speed, cfg.cruise*n/20., 0., cfg, start);
        if (worst(candidate.xy, people, cfg).probability < accept) {
          choice = candidate;
          found = true;
        }
      }
    };
  if (!meeting && !(recent && memory.offset != 0.)) {slow_down(cfg.cruise*0.25);}

  // Best way past on one side. Score 0 is good enough, infinity means a wall or furniture.
  auto pass_on = [&](double sign) {
      std::pair<double, Reference> best{std::numeric_limits<double>::infinity(), {}};
      for (const auto & pass : {Point{0.30, 0.65}, Point{0.50, 0.65}, Point{0.80, 0.65},
          Point{0.50, 0.35}, Point{0.80, 0.35}, Point{0.80, 0.12}, Point{hint, creep}}) {
        if (waiting != (pass.x == hint && pass.y == creep)) {continue;}
        const double offset = sign*std::min(pass.x, cfg.lateral*steps*dt + std::max(0., start*sign));
        auto candidate = v3::trial(path, speed, cfg.cruise*std::max(pass.y, floor), offset, cfg, start);
        if (!clear(candidate)) {continue;}
        // Slow enough never to reach a standing person is not a way past them.
        const auto line = v3::trial(path, cfg.cruise, cfg.cruise, offset, cfg, offset);
        for (bool squeeze : {false, true}) {
          if (squeeze && !person.standing) {continue;}
          const double chance = std::max(worst(candidate.xy, people, cfg, squeeze).probability,
              person.standing ? conflict(line.xy, person, radius_for(person, cfg, squeeze)).probability : 0.);
          const double score = chance < accept ? 0. : chance + (squeeze ? 0.2 : 0.);
          if (score < best.first - 1.e-3) {
            candidate.passing = true;
            candidate.squeeze = squeeze;
            best = {score, candidate};
          }
        }
        if (best.first == 0.) {break;}
      }
      return best;
    };
  if (!found && cfg.lateral > 0.) {
    auto best = pass_on(side);
    // The other side only when this one is blocked, or when the person now moves to this side
    // and there is still time to change. A late swap would cut across in front of them.
    if (!std::isfinite(best.first) || doubtful) {
      const auto other = pass_on(-side);
      if (other.first < best.first - 0.05 || (contradicted && other.first <= best.first)) {best = other;}
    }
    // Without a clean way past, give as much room as there is time for: stepping aside halfway
    // still shows where the robot is going. Only someone crossing can be
    // served better by a stop: standing still in front of a person walking up solves nothing.
    const double wait = meeting ? 2. : worst(choice.xy, people, cfg).probability;
    if (best.first < wait) {
      choice = best.second;
      found = true;
    }
  }
  if (!found) {slow_down(0.);}

  const bool moved = choice.offset != 0.;
  memory = {c.id, c.probability >= enter ? stamp : memory.last_conflict, moved ? stamp : memory.last_side,
    moved ? (choice.offset > 0. ? 1. : -1.) : memory.side, choice.offset,
    moved && choice.offset*memory.side < 0. ? -1. : memory.doubt, 0, -1.};
  choice.active = true;
  result.ref = choice;
  return result;
}

// Same tracking terms as V3. Proximity is the personal zone averaged over the position error, so
// a confident forecast is a narrow high wall and an unsure one a wide low hill.
struct Zone
{
  std::array<std::array<double, 4>, steps + 1> shape{};
  Curve xy{};
};

inline std::vector<Zone> zones(
  const Reference & ref, const std::vector<Person> & people, const Config & cfg)
{
  std::vector<Zone> result;
  for (const auto & p : people) {
    const double width = radius_for(p, cfg, ref.squeeze)/1.6, base = width*width;
    Zone z;
    z.xy = p.xy;
    for (int i = 0; i <= steps; ++i) {
      const auto & s = p.spread[i];
      const double a = s.xx+base, b = s.xy, d = s.yy+base, det = a*d-b*b;
      z.shape[i] = {d/det, -b/det, a/det, base/std::sqrt(det)};
    }
    result.push_back(z);
  }
  return result;
}

template<class Sample>
double penalty(
  const Reference & ref, const std::vector<Zone> & people, double duration, Sample sample)
{
  if (!ref.active || !(duration > 0.)) {return 0.;}
  double excess = 0., lateral = 0., peak = 0.;
  int count = 0;
  Point error;
  for (int i = 1; i <= steps; ++i) {
    if (i*dt <= duration + 1.e-6) {
      error = sample(i*dt) - ref.xy[i];
      const double ahead = error.dot(ref.direction[i]);
      excess += ref.passing ? std::abs(ahead) : std::max(0., ahead);
      if (ref.offset != 0.) {lateral += std::abs(error.dot(ref.direction[i].left()));}
      ++count;
    }
    if (i % 2) {continue;}
    const Point robot = ref.xy[i] + error;
    for (const auto & z : people) {
      const Point d = robot - z.xy[i];
      if (d.squared() > 6.25) {continue;}
      const auto & s = z.shape[i];
      peak = std::max(peak, s[3]*std::exp(-0.5*(s[0]*d.x*d.x + 2.*s[1]*d.x*d.y + s[2]*d.y*d.y)));
    }
  }
  return (6.*excess + 8.*lateral)/std::max(1, count) + 2.*peak;
}
}  // namespace social_grid::v4
