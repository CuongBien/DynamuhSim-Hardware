#pragma once

#include <deque>
#include <string>
#include "risk.hpp"

// Notices that the robot no longer gets anywhere and offers MPPI a small way out: step aside, step back, or go around.
// It only proposes. MPPI still samples the motion, its obstacle critics and the collision monitor still have the last word.
//
// Rules that keep a way out from becoming an accident:
//   every pose on it is free on the costmap with `margin` around the footprint. Unknown and off the map count as occupied;
//   stepping back only follows the robot's own tracks, where it drove moments ago. No sensor looks at the floor there;
//   it is never riskier for people than standing still, in the worst scenarios of everybody nearby;
//   all of this is checked again in every control cycle. The first doubt ends it, and the robot stands;
//   it is slow, short, and after `tries` attempts at one place the robot stands and leaves it to Nav2's own recovery.
namespace social_grid::escape
{
using v3::Point;
using v3::Reference;
using v3::dt;
using v3::steps;

struct Config
{
  double after = 0.;        // seconds without progress that count as stuck, 0 switches all of this off
  double progress = 0.10;   // less than this far in that time, metres
  double patience = 5.;     // wait this long for somebody whose forecast shows them leaving
  double side_speed = 0.16, back_speed = 0.10;  // m/s
  double margin = 0.04;     // around the footprint, metres
  double most_back = 0.40;  // metres
  double accept = 0.20;     // harm below which a way counts as open
  int tries = 4;            // ways out at one place,
  double rest = 10.;        // then stand for this long, s
  bool valid() const
  {
    return after >= 0 && after <= 30 && progress > 0 && progress <= 0.5 && patience >= 0 && side_speed > 0 && side_speed <= 0.25 &&
           back_speed > 0 && back_speed <= 0.15 && margin >= 0 && margin <= 0.2 && most_back >= 0 && most_back <= 1 &&
           accept > 0 && accept < 1 && tries >= 1 && rest >= 0;
  }
};

struct Mark {double t; Point p; double yaw;};

struct Memory
{
  std::deque<Mark> trail;      // where the robot has been, newest last
  std::deque<Mark> recent;     // the same for the last `after` seconds, to measure progress
  double stuck = -1., started = -1., until = -1., rest = -1.;
  int tries = 0;
  Point origin;                // place of the first attempt
  std::vector<Point> way;      // the way out being followed
  double speed = 0.;
  std::string name, last;      // last: the way out before this one
  double searched = -1.;       // when the ways out were last compared
};

struct Result
{
  bool moving = false;
  Reference ref;
  std::string state;           // "", WAIT, HOLD, or the way out
  double stuck_s = 0.;
};

inline double length(Point p) {return std::sqrt(p.squared());}

// Position after `distance` metres on a polyline, its last point beyond the end.
inline Point along(const std::vector<Point> & way, double distance)
{
  for (size_t i = 1; i < way.size(); ++i) {
    const Point d = way[i]-way[i-1];
    const double l = length(d);
    if (distance <= l) {return l > 1.e-9 ? way[i-1] + d*(distance/l) : way[i];}
    distance -= l;
  }
  return way.back();
}

inline double length(const std::vector<Point> & way)
{
  double sum = 0.;
  for (size_t i = 1; i < way.size(); ++i) {sum += length(way[i]-way[i-1]);}
  return sum;
}

// The robot's own tracks backwards, at most `distance` metres. Empty when it has not driven here that far.
inline std::vector<Point> tracks_back(const std::deque<Mark> & trail, Point here, Point forward, double distance)
{
  std::vector<Point> way{here};
  double left = distance;
  for (auto it = trail.rbegin(); it != trail.rend() && left > 1.e-6; ++it) {
    const Point d = it->p-way.back();
    const double l = length(d);
    if (l < 0.02) {continue;}
    if (d.dot(forward) > 0. || l > 0.25) {break;}  // tracks that lead forward, or a jump of the odometry
    way.push_back(l <= left ? it->p : way.back() + d*(left/l));
    left -= l;
  }
  if (left > 0.02) {way.clear();}
  return way;
}

// free(position, yaw, margin): the footprint with this margin is on known, unoccupied cells.
template<class Free>
bool passable(const std::vector<Point> & way, double yaw, const Config & cfg, Free free)
{
  const double total = length(way);
  // Something may already be closer than the margin. Then the way must leave it: free without the margin from the
  // first pose on, and with it after 0.12 m and at the end.
  const bool tight = !free(way.front(), yaw, cfg.margin);
  for (double s = 0.; ; s += 0.03) {
    const double at = std::min(s, total);
    if (!free(along(way, at), yaw, tight && at < 0.12 ? 0. : cfg.margin)) {return false;}
    if (at >= total) {return true;}
  }
}

inline const char * label(const std::string & name)
{
  for (const char * known : {"GO", "GO_LEFT", "GO_RIGHT", "SIDE_LEFT", "SIDE_RIGHT", "BACK"}) {if (name == known) {return known;}}
  return "GO";
}

inline Reference follow(const std::vector<Point> & way, double done, double speed, Point forward)
{
  Reference ref;
  ref.active = ref.passing = ref.escape = true;
  ref.speed = speed;
  for (int i = 0; i <= steps; ++i) {
    ref.xy[i] = along(way, done + speed*i*dt);
    ref.direction[i] = forward;
  }
  return ref;
}

// Undoing the last way out only leads back to where the robot was stuck.
inline bool opposite(const std::string & a, const std::string & b)
{
  return (a == "SIDE_LEFT" && b == "SIDE_RIGHT") || (a == "SIDE_RIGHT" && b == "SIDE_LEFT");
}

struct Opening {double metres = 0.; double offset = 0.; Reference ref;};

// How far the robot gets from the start of this route within 3.5 s, on the best offset, before a wall or a person.
template<class Free>
Opening opening(
  const std::vector<Point> & path, double start, const risk::Scene & scene, const v3::Config & cfg, const Config & own, Free free,
  int side = 0)  // -1 or 1: only on this side of start or straight on from it
{
  Opening best;
  auto real = cfg;
  real.lateral *= cfg.agility;  // the robot moves aside more slowly than its limit
  for (double offset : {0., -.25, .25, -.4, .4, -.55, .55, -.7, .7, -.85, .85, -1.1, 1.1}) {
    if ((offset != 0. && cfg.lateral <= 0.) || side*(offset-start) < -0.15) {continue;}
    const auto ref = v3::trial(path, 0., 0.65*cfg.cruise, offset, real, start);
    int reach = steps;
    if (!scene.bodies.empty()) {
      const auto all = risk::assess(ref.xy, scene);
      if (all.total() >= own.accept) {  // until when is it fine?
        for (reach = 0; reach + 2 <= steps && all.at[reach + 2] < 0.5*own.accept; reach += 2) {}
      }
    }
    double metres = 0.;
    for (int i = 1; i <= reach; ++i) {
      const Point d = ref.direction[i];
      if (i % 2 == 0 && !free(ref.xy[i], std::atan2(d.y, d.x), own.margin)) {break;}
      metres += std::max(0., (ref.xy[i]-ref.xy[i-1]).dot(d));
    }
    metres -= 0.05*std::abs(offset-start);
    if (metres > best.metres) {best = {metres, offset, ref};}
  }
  return best;
}

// One control cycle. path starts beside the robot, start is the robot's offset to the left of it, room is how far the
// route still goes. people: with joint scenarios.
template<class Free>
Result step(
  double now, Point here, double yaw, const std::vector<Point> & path, double start, double room,
  const std::vector<v4::Person> & people, const v3::Config & cfg, const Config & own, Memory & m, Free free)
{
  Result result;
  if (own.after <= 0.) {return result;}
  if (!m.recent.empty() && (now < m.recent.back().t || now-m.recent.back().t > 1. || length(here-m.recent.back().p) > 0.5)) {
    m = {};  // time went back, the controller paused, or odometry jumped: nothing known about this place
  }
  if (m.trail.empty() || length(here-m.trail.back().p) >= 0.03) {m.trail.push_back({now, here, yaw});}
  while (m.trail.size() > 60 || (!m.trail.empty() && now-m.trail.front().t > 60.)) {m.trail.pop_front();}
  m.recent.push_back({now, here, yaw});
  while (m.recent.size() > 1 && now-m.recent[1].t >= own.after) {m.recent.pop_front();}
  if (m.tries && length(here-m.origin) > 1.0) {m.tries = 0; m.rest = -1.; m.last.clear();}
  if (path.size() < 2 || room < 0.35) {  // at the goal, or no route
    m.way.clear();
    m.stuck = -1.;
    return result;
  }
  Point forward = path[1]-path[0];
  for (size_t i = 2; i < path.size() && length(forward) < 0.05; ++i) {forward = path[i]-path[0];}
  if (length(forward) < 1.e-6) {return result;}
  forward = forward*(1./length(forward));
  const Point left = forward.left();
  const auto scene = risk::scene_of(people, cfg, here);
  auto stand = [&] {v3::Curve c; c.fill(here); return c;};
  auto even = scene;
  even.cfg.still = 1.;  // compares places: a way that leads away from somebody is no worse than standing near them
  auto harm = [&](const v3::Curve & c) {
      return risk::assess(c, even, false, 25, 0, 0.1).total();
    };
  auto safe = [&](const std::vector<Point> & way, double speed) {
      if (!passable(way, yaw, own, free)) {return false;}
      if (people.empty()) {return true;}
      const double moving = harm(follow(way, 0., speed, forward).xy);
      return moving < own.accept || moving <= harm(stand()) + 0.02;
    };

  auto begin = [&](const std::vector<Point> & way, const std::string & name, double speed) {
      m.way = way;
      m.name = m.last = name;
      m.speed = speed;
      m.started = now;
      m.until = now + length(way)/speed + 2.;
      result.moving = true;
      result.state = name;
      result.ref = follow(way, 0., speed, forward);
      result.ref.name = label(name);
    };
  auto go_on = [&](const Opening & open) {
      std::vector<Point> way{here};
      for (int i = 1; i <= steps && length(way) < std::min(open.metres, 1.2); ++i) {way.push_back(open.ref.xy[i]);}
      const std::string name = open.offset > start + 0.02 ? "GO_LEFT" : open.offset < start - 0.02 ? "GO_RIGHT" : "GO";
      if (m.last == name || !safe(way, 0.5*cfg.cruise)) {return false;}
      begin(way, name, 0.5*cfg.cruise);
      return true;
    };

  // 1. On a way out: go on only while it is still as safe as when it was chosen.
  if (!m.way.empty()) {
    result.stuck_s = m.stuck >= 0. ? now-m.stuck : 0.;
    const double total = length(m.way);
    double done = 0., nearest = std::numeric_limits<double>::infinity();
    for (double s = 0.; s <= total + 1.e-6; s += 0.02) {
      const double d = (along(m.way, s)-here).squared();
      if (d < nearest) {nearest = d; done = s;}
    }
    std::vector<Point> rest{here};
    for (double s = done + 0.03; s < total; s += 0.03) {rest.push_back(along(m.way, s));}
    rest.push_back(m.way.back());
    const bool arrived = total-done < 0.02, late = now > m.until, astray = nearest > 0.15*0.15;
    if (!arrived && !late && !astray && safe(rest, m.speed)) {
      result.moving = true;
      result.state = m.name;
      result.ref = follow(m.way, done, m.speed, forward);
      result.ref.name = label(m.name);
      return result;
    }
    m.way.clear();
    m.recent.clear();  // measure progress anew from here
    m.recent.push_back({now, here, yaw});
    if (!arrived) {
      m.last = m.name;
    } else if (m.name.rfind("GO", 0) != 0) {
      // Go on through the opening this step was made for. The route still leads back into the place that was blocked.
      const int side = m.name == "SIDE_LEFT" ? 1 : m.name == "SIDE_RIGHT" ? -1 : 0;
      const auto open = opening(path, start, scene, cfg, own, free, side);
      if (open.metres >= 0.5 && go_on(open)) {return result;}
    }
  }

  // 2. Is it stuck at all? Turning on the spot is progress as well.
  const auto & old = m.recent.front();
  const double turned = std::abs(std::remainder(yaw-old.yaw, 2.*M_PI));
  if (now-old.t < own.after - 1.e-3 || length(here-old.p) >= own.progress || turned > 0.25) {
    if (length(here-old.p) >= own.progress || turned > 0.25) {m.stuck = -1.;}
    if (m.stuck >= 0.) {result.stuck_s = now-m.stuck;}
    return result;
  }
  if (m.stuck < 0.) {m.stuck = old.t;}
  result.stuck_s = now-m.stuck;
  if (now < m.rest) {result.state = "HOLD"; return result;}
  if (m.tries >= own.tries) {
    m.rest = now + own.rest;
    m.tries = 0;
    result.state = "HOLD";
    return result;
  }

  // 3. The far forecast shows them leaving: waiting is the polite way out, for a while.
  if (!people.empty() && result.stuck_s < own.after + own.patience) {
    const auto on = v3::trial(path, 0., 0.65*cfg.cruise, 0., cfg, start);
    if (risk::assess(on.xy, scene).total() >= own.accept) {
      for (int wait : {10, 20}) {
        v3::Curve later;
        for (int i = 0; i <= steps; ++i) {later[i] = i < wait ? on.xy[0] : on.xy[i-wait];}
        if (risk::assess(later, scene).total() < 0.5*own.accept) {result.state = "WAIT"; return result;}
      }
    }
  }

  // 4. Compare the ways out by how far the robot would get afterwards. Not in every cycle: it takes a few milliseconds.
  if (m.searched >= 0. && now >= m.searched && now-m.searched < 0.19) {result.state = "HOLD"; return result;}
  m.searched = now;
  const auto now_open = opening(path, start, scene, cfg, own, free);
  if (now_open.metres >= 0.5 && go_on(now_open)) {  // there is a way, MPPI just does not take it
    if (!m.tries++) {m.origin = here;}
    return result;
  }
  double best = now_open.metres + 0.25;
  std::vector<Point> way;
  double speed = own.side_speed;
  std::string name;
  // Room for somebody who wants to come past: how far the nearest of them stays away from here in all scenarios.
  auto space = [&](Point p) {
      double least = 3.;
      for (const auto & q : people) {
        for (const auto & f : q.futures) {for (int i = 0; i <= steps; i += 5) {least = std::min(least, length(f[i]-p));}}
      }
      return least;
    };
  double wider = people.empty() ? 1.e9 : space(here) + 0.15;
  std::vector<Point> aside;
  std::string aside_name;
  if (best < 1.e6) {
    std::vector<std::pair<std::string, std::vector<Point>>> offers;
    if (cfg.lateral > 0.) {
      for (double d : {0.20, 0.35, 0.50, 0.65, 0.85, 1.05, 1.25}) {  // the far ones lead around a group of people
        offers.push_back({"SIDE_RIGHT", {here, here-left*d}});
        offers.push_back({"SIDE_LEFT", {here, here+left*d}});
      }
    }
    for (double d : {0.20, own.most_back}) {
      if (d <= own.most_back) {offers.push_back({"BACK", tracks_back(m.trail, here, forward, d)});}
    }
    for (const auto & [label, offer] : offers) {
      if (offer.size() < 2) {continue;}
      const double pace = label == "BACK" ? own.back_speed : own.side_speed;
      if (!safe(offer, pace)) {continue;}
      const Point end = offer.back(), moved = end-here;
      auto ahead = path;
      ahead[0] = ahead[0] + forward*moved.dot(forward);
      const double cost = 0.3*length(offer) + (label == "BACK" ? 0.05 : 0.) + (opposite(label, m.last) ? 0.5 : 0.);
      const double gain = opening(ahead, start + moved.dot(left), scene, cfg, own, free).metres - cost;
      if (gain > best) {best = gain; way = offer; name = label; speed = pace;}
      const double room_there = space(end) - (opposite(label, m.last) ? 0.5 : 0.);
      if (room_there > wider) {wider = room_there; aside = offer; aside_name = label;}
    }
    if (way.empty() && !aside.empty()) {way = aside; name = aside_name; speed = name == "BACK" ? own.back_speed : own.side_speed;}
  }
  if (way.empty()) {result.state = "HOLD"; return result;}  // nothing safe is better than standing
  if (!m.tries++) {m.origin = here;}
  begin(way, name, speed);
  return result;
}
}  // namespace social_grid::escape
