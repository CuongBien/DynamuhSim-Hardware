#pragma once

#include "escape.hpp"

// Many people at once, coming towards the robot or across its way: not a gap to slip through but a stream to let pass.
// The 20 joint scenarios tell the two apart. `crowd` is how many people the robot would meet on average if it kept going,
// and the best way past is only taken when it stays harmless in nearly all scenarios. Otherwise the robot looks for the
// place nearby that is least in anybody's way, goes there, stands, and goes on when the way ahead is clear again.
// Everything on the way there is checked in every cycle like a way out of a deadlock (escape.hpp).
namespace social_grid::courtesy
{
using v3::Point;
using v3::Reference;
using v3::dt;
using v3::steps;

struct Config
{
  double crowd = 0.;       // people met on average that make it a stream, 0 switches all of this off
  double accept = 0.3;     // harm in the worst scenarios below which slipping past is fine
  double out = 0.15;       // a place counts as out of the way below this (see in_the_way)
  double speed = 0.35;     // m/s forward on the way to the side
  double most_side = 1.4, most_ahead = 0.9;  // metres
  double clear = 0.6;      // the way must stay clear this long before going on, s
  double patience = 30.;   // stand at most this long, s
  bool valid() const
  {
    return crowd >= 0 && crowd <= 20 && accept > 0 && accept < 1 && speed > 0 && speed <= 0.5 && most_side >= 0 && most_side <= 3 &&
           most_ahead >= 0 && most_ahead <= 3 && clear >= 0 && patience > 0;
  }
};

struct Memory
{
  bool aside = false;
  std::vector<Point> way;
  double since = -1., free_since = -1., checked = -1., rest = -1.;
  int moves = 0;  // places tried for this stream
};

struct Result {bool moving = false; Reference ref; double crowd = 0.; std::string state;};

// How many people the robot meets on this motion, averaged over the scenarios. After 3.5 s everybody, the robot too, goes
// on for `more` seconds as in the last one: a slow robot has to see a stream early to get out of its way.
inline double met(const v3::Curve & robot, const std::vector<v4::Person> & people, double radius, double more = 0.)
{
  const Point own = robot[steps]-robot[steps-10];
  double sum = 0.;
  for (const auto & p : people) {
    int hits = 0;
    for (const auto & f : p.futures) {
      bool hit = false;
      for (int i = 0; i <= steps && !hit; i += 2) {hit = (f[i]-robot[i]).squared() < radius*radius;}
      if (!hit && more > 0.) {
        const Point gap = f[steps]-robot[steps];
        hit = v3::segment_squared(gap, gap + (f[steps]-f[steps-10]-own)*more) < radius*radius;
      }
      hits += hit;
    }
    if (!p.futures.empty()) {sum += double(hits)/p.futures.size();}
  }
  return sum;
}

// How far people would have to step aside for a robot at this place within the next 8 s, in radii, summed over them and
// averaged over the scenarios. Squared: the middle between two lanes is better than near one of them. Somebody who brushes
// past at 0.6 m counts little, somebody walking straight at it fully.
inline double in_the_way(Point spot, const std::vector<v4::Person> & people, double radius)
{
  double sum = 0.;
  for (const auto & p : people) {
    double detour = 0.;
    for (const auto & f : p.futures) {
      const Point last = f[steps], step = (f[steps]-f[steps-10])*4.5;  // on as in the last second
      const double d2 = std::min(v3::segment_squared(f[0]-spot, last-spot), v3::segment_squared(last-spot, last+step-spot));
      if (d2 < radius*radius) {detour += (1. - std::sqrt(d2)/radius)*(1. - std::sqrt(d2)/radius);}
    }
    if (!p.futures.empty()) {sum += detour/p.futures.size();}
  }
  return sum;
}

// People met on the way to the side after the 3.5 s the plans look ahead: a slow sidestep of 1.3 m takes 7 s. Going half
// way and being caught there would be the worst place of all.
inline double caught_later(const std::vector<Point> & way, double speed, const std::vector<v4::Person> & people, double radius)
{
  const double total = escape::length(way);
  double sum = 0.;
  if (speed <= 0. || total <= speed*steps*dt) {return 0.;}
  for (const auto & p : people) {
    int hits = 0;
    for (const auto & f : p.futures) {
      const Point v = f[steps]-f[steps-10];
      for (double t = steps*dt; speed*t < total + 0.5*speed; t += 0.25) {
        const Point robot = escape::along(way, speed*t), person = f[steps] + v*(t-steps*dt);
        if ((person-robot).squared() < radius*radius) {++hits; break;}
      }
    }
    if (!p.futures.empty()) {sum += double(hits)/p.futures.size();}
  }
  return sum;
}

inline Reference to_the_side(const std::vector<Point> & way, double done, const Config & own, double lateral, Point forward)
{
  const Point d = way.back()-way.front();
  const double l = escape::length(d);
  const double time = std::max(std::abs(d.dot(forward))/own.speed, std::abs(d.dot(forward.left()))/std::max(lateral, 0.05));
  auto ref = escape::follow(way, done, l > 0.02 ? l/time : 0., forward);
  ref.name = l > 0.02 && done < l - 0.03 ? "ASIDE" : "STOP";
  return ref;
}

template<class Free>
Result step(
  double now, Point here, double yaw, const std::vector<Point> & path, double start, const v4::Plan & plan,
  const std::vector<v4::Person> & everybody, const v3::Config & cfg, const Config & own, const escape::Config & way_cfg, Memory & m, Free free)
{
  Result result;
  if (own.crowd <= 0. || path.size() < 2) {return result;}
  // Only people who walk: waiting for a group that stands and talks would never end.
  std::vector<v4::Person> people;
  for (const auto & p : everybody) {if (!p.standing) {people.push_back(p);}}
  Point forward = path[1]-path[0];
  for (size_t i = 2; i < path.size() && escape::length(forward) < 0.05; ++i) {forward = path[i]-path[0];}
  if (escape::length(forward) < 1.e-6) {return result;}
  forward = forward*(1./escape::length(forward));
  const Point left = forward.left();
  const double lateral = cfg.lateral*cfg.agility;
  const auto scene = risk::scene_of(everybody, cfg, here);
  const auto on = v3::trial(path, 0.65*cfg.cruise, cfg.cruise, 0., cfg, start);
  result.crowd = met(on.xy, people, cfg.radius);
  auto harm = [&](const Reference & ref) {return risk::assess(ref.xy, scene, false, steps, 0, 0.25).total();};
  v3::Curve still;
  still.fill(here);
  // Safe to be moving: nobody comes close in the next 1.5 s, or no closer than if the robot stood.
  const double stand = risk::assess(still, scene, false, cfg.near_steps(), 0, 0.1).total() + 0.02;
  auto safe = [&](const Reference & ref) {
      return risk::assess(ref.xy, scene, false, cfg.near_steps(), 0, 0.1).total() < std::max(way_cfg.accept, stand);
    };
  auto passable = [&](const std::vector<Point> & way) {return escape::passable(way, yaw, way_cfg, free);};
  auto price = [&](const std::vector<Point> & way) {  // of standing at its end, without the effort of going there
      const auto ref = to_the_side(way, 0., own, lateral, forward);
      return 0.5*in_the_way(way.back(), people, cfg.radius) + caught_later(way, ref.speed, people, cfg.body) + 3.*harm(ref);
    };
  // The place nearby that is least in the way and safe to reach.
  auto best_place = [&](double best) {
      std::vector<Point> way;
      for (double side = 0.; side <= own.most_side + 1.e-6; side += 0.1) {
        for (double sign : {-1., 1.}) {
          if (side == 0. && sign > 0.) {continue;}
          for (double ahead = 0.; ahead <= own.most_ahead + 1.e-6; ahead += 0.3) {
            // Right-hand side of the way when both are as good.
            const double effort = 0.10*side + 0.05*ahead + (sign > 0. ? 0.05 : 0.);
            const std::vector<Point> offer{here, here + left*(sign*side) + forward*ahead};
            if (effort + 0.5*in_the_way(offer.back(), people, cfg.radius) >= best) {continue;}
            const double cost = effort + price(offer);
            if (cost >= best || !passable(offer) || !safe(to_the_side(offer, 0., own, lateral, forward))) {continue;}
            best = cost;
            way = offer;
          }
        }
      }
      return way;
    };

  if (m.aside) {
    const double total = escape::length(m.way);
    double done = 0., nearest = std::numeric_limits<double>::infinity();
    for (double s = 0.; s <= total + 1.e-6; s += 0.02) {
      const double d = (escape::along(m.way, s)-here).squared();
      if (d < nearest) {nearest = d; done = s;}
    }
    // On again when nobody is on the way any more, not at the first gap.
    if (result.crowd < 0.5) {
      if (m.free_since < 0.) {m.free_since = now;}
    } else {m.free_since = -1.;}
    const bool clear = m.free_since >= 0. && now-m.free_since >= own.clear;
    if (clear || now-m.since > own.patience || nearest > 0.3*0.3) {
      if (!clear) {m.rest = now + 5.;}
      m.aside = false;
      m.way.clear();
      m.free_since = -1.;
      return result;
    }
    std::vector<Point> rest{here};
    for (double s = done + 0.03; s < total; s += 0.03) {rest.push_back(escape::along(m.way, s));}
    rest.push_back(m.way.back());
    auto ref = to_the_side(m.way, done, own, lateral, forward);
    if (total-done > 0.03 && (!passable(rest) || !safe(ref))) {
      m.way = {here, here};  // not that way any more: stand here
      ref = to_the_side(m.way, 0., own, lateral, forward);
    }
    // More people have come into view and the place turns out to be in their way: a clearly better one, a few times at most.
    if (m.moves < 3 && now-m.checked >= 0.4 && result.crowd >= 0.5) {
      m.checked = now;
      const auto better = best_place(price({here, m.way.back()}) - 0.3);
      if (!better.empty()) {
        ++m.moves;
        m.way = better;
        ref = to_the_side(m.way, 0., own, lateral, forward);
      }
    }
    result.moving = true;
    result.state = "ASIDE";
    result.ref = ref;
    return result;
  }

  if (now < m.rest || result.crowd < 0.5 || met(on.xy, people, cfg.radius, 2.5) < own.crowd) {return result;}
  // The best way past, as risk.hpp found it: does it touch nobody's way in nearly all scenarios?
  const auto & past = plan.ref.active ? plan.ref.xy : on.xy;
  if (plan.ref.speed > 0. && met(past, people, cfg.body) < 0.5 && risk::assess(past, scene, false, steps, 0, 0.25).total() < own.accept) {
    return result;
  }
  if (m.checked >= 0. && now >= m.checked && now-m.checked < 0.19) {return result;}
  m.checked = now;
  const auto way = best_place(std::numeric_limits<double>::infinity());
  // Only a place that is really out of the way, reached before they are there. Standing between their lanes bothered
  // people more in the simulation than driving on, and a robot that sidesteps at 0.19 m/s often cannot make it.
  if (way.empty()) {return result;}
  const auto there = to_the_side(way, 0., own, lateral, forward);
  if (in_the_way(way.back(), people, cfg.radius) > own.out || caught_later(way, there.speed, people, cfg.body) > 0.2) {return result;}
  m.aside = true;
  m.way = way;
  m.since = now;
  m.moves = 0;
  m.free_since = -1.;
  result.moving = true;
  result.state = "ASIDE";
  result.ref = there;
  return result;
}
}  // namespace social_grid::courtesy
