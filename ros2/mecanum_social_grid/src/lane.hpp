#pragma once

#include <deque>
#include <optional>
#include <string>
#include "escape.hpp"

// Face to face with one to three people in a corridor. The other planners offer sidesteps relative to the route, which in a
// corridor of 1.8 m end at a wall or in the person, and they decide when somebody is 2 m away. A robot that moves aside at
// 0.2 m/s needs 3 s for that, and somebody walking towards it covers 4 m in this time.
// Here the free width of the corridor is measured on the costmap, the forecast says where across it each person will be when
// they meet, and the robot keeps to the side of them with more room, from far away. It moves forward only as fast as the sidestep
// allows: right in front of somebody who stopped it moves purely sideways, then on. Without a gap it waits at a distance.
// It only proposes. MPPI samples the motion, its obstacle critics and the collision monitor have the last word.
namespace social_grid::lane
{
using v3::Point;
using v3::Reference;
using v3::dt;
using v3::steps;

struct Config
{
  double ahead = 0.;         // metres ahead at which people walking towards the robot count, 0 switches all of this off
  double standing = 3.0;     // the same for people who stand
  double width = 2.4;        // a corridor leaves the centre of the robot at most this much, metres
  double contact = 0.36;     // body of a person and half a robot, centre to centre
  double person = 0.30, wall = 0.10;  // comfortable gaps beyond that and beyond the footprint
  double tight = 0.10;       // the smallest gap to a person that is a way through
  double standoff = 1.2;     // wait this far away from people who fill the corridor, where the camera still recognises them
  double keep = 20.;         // s for which somebody near is remembered while the LiDAR still sees something in their place
  bool valid() const
  {
    return ahead >= 0 && ahead <= 8 && standing > 0 && standing <= 5 && width > 0 && width <= 4 && contact >= 0.2 && contact <= 0.6 &&
           person > 0 && person <= 0.6 && wall > 0 && wall <= 0.4 && tight > 0 && tight <= person &&
           standoff >= 0.6 && standoff <= 2 && keep >= 0 && keep <= 60;
  }
};

struct Known
{
  uint64_t id = 0;
  Point p, v;                 // smoothed: a single forecast of somebody who stands may point a metre aside
  bool standing = false;
  bool stood = false;         // when the camera lost them: their place is certain
  double seen = 0.;           // last time in the forecasts, s
  double there = 0.;          // last time that the LiDAR saw something in their place
  double at = 0.;             // time of p
  Point place;                // where the LiDAR last confirmed them
  double drift = 0.;          // how far aside they will have moved when the robot meets them, smoothed
  int side = 0;               // of them on which the robot passes, 1: left
};

struct Memory
{
  Point axis;                 // along the corridor
  double measured = -1.;      // when the axis was
  double held = -1.;          // last cycle in which it was known
  double last = -1.;          // cycle before this one
  std::vector<Known> known;
  std::deque<escape::Mark> recent;
  double rest = -1.;          // no proposals until then: this way did not work
  double doubt = -1.;         // since when the side taken looks wrong
  double beside = -1.;        // last cycle in which it was passing somebody
};

using Result = escape::Result;

constexpr int cells = 65;     // offsets across the corridor
constexpr double cell = 0.05;
constexpr double between = 0.80;  // metres between two people that let the robot change sides
constexpr double unseen = 4.;     // s to wait for somebody whom only the LiDAR sees
constexpr double commit = 4.5;  // metres from somebody at which the side to pass them is settled
inline double offset_of(int k) {return (k-cells/2)*cell;}

// Which offsets are free between two distances ahead. People are not walls: cells are skipped as far around them as the robot
// has to stay away anyway.
template<class Open>
std::array<bool, cells> profile(Point here, Point axis, const std::vector<Known> & people, Open open, double from = -0.15, double to = 1.2)
{
  std::array<bool, cells> free{};
  const Point left = axis.left();
  for (int k = 0; k < cells; ++k) {
    free[k] = true;
    for (double s = from; s <= to && free[k]; s += 0.05) {
      const Point p = here + axis*s + left*offset_of(k);
      free[k] = open(p) || std::any_of(people.begin(), people.end(), [&](const auto & q) {return (q.p-p).squared() < 0.46*0.46;});
    }
  }
  return free;
}

// The part of it around an offset, first and last cell. {0, -1}: something is there.
inline std::array<int, 2> strip(const std::array<bool, cells> & free, double offset = 0.)
{
  const int at = std::clamp<int>(std::lround(offset/cell) + cells/2, 0, cells-1);
  int middle = -1;
  for (int d = 0; d <= 6 && middle < 0; ++d) {  // it may already be close to a wall
    if (at-d >= 0 && free[at-d]) {middle = at-d;} else if (at+d < cells && free[at+d]) {middle = at+d;}
  }
  if (middle < 0) {return {0, -1};}
  int low = middle, high = middle;
  while (low > 0 && free[low-1]) {--low;}
  while (high + 1 < cells && free[high+1]) {++high;}
  return {low, high};
}

// Direction in which the free strip is widest, the middle of all that are equally good.
template<class Open>
Point direction(Point here, Point guess, const std::vector<Known> & people, Open open)
{
  int best = 0, count = 0;
  double sum = 0.;
  for (int a = -8; a <= 8; ++a) {
    const double angle = a*0.05;
    const Point axis = guess*std::cos(angle) + guess.left()*std::sin(angle);
    const auto s = strip(profile(here, axis, people, open, -0.60, 1.30));
    const int width = s[1]-s[0]+1;
    if (width > best) {best = width; count = 0; sum = 0.;}
    if (width == best) {++count; sum += angle;}
  }
  const double angle = count ? sum/count : 0.;
  return guess*std::cos(angle) + guess.left()*std::sin(angle);
}

struct Meeting
{
  Known * who = nullptr;
  double at = 0., when = 0.;  // metres along the corridor and seconds until robot and person are side by side
  double lateral = 0., unsure = 0.;  // where across the corridor the person is then, from the robot
  double present = 0.;        // where across it they are now
  double closing = 0.;        // how fast they come, m/s
  double distance = 0.;       // along the corridor, now
  std::array<int, 2> strip{};  // free offsets there
  bool beside = false;        // too late to change sides
};

struct Choice {bool found = false; std::vector<double> offsets; size_t blocked = 0; double cost = 0.;};

// One offset per person, nearest first: gaps to people and walls, and enough way between two people to change sides.
// hold: only the sides already settled.
inline Choice choose(
  const std::vector<Meeting> & met, const Config & own,
  double cruise, double sideways, bool hold)
{
  constexpr double never = 1.e9;
  Choice result;
  std::vector<std::array<double, cells>> total(met.size());
  std::vector<std::array<int, cells>> before(met.size());
  for (size_t i = 0; i < met.size(); ++i) {
    const auto & m = met[i];
    const auto & s = m.strip;
    bool any = false;
    // Until the side is settled: the one with more room, and the right one if both are the same within 5 cm. By where they
    // walk now: 5 m away the forecast may turn somebody 0.4 m aside who walks straight on.
    const double room_left = offset_of(s[1])-m.present, room_right = m.present-offset_of(s[0]);
    auto narrower = [&](int side) {
        const double less = side > 0 ? room_right-room_left : room_left-room_right;
        return std::abs(less) <= 0.05 ? (side > 0 ? 0.1 : 0.) : less > 0. ? 0.2 + std::min(1., 2.*less) : 0.;
      };
    for (int k = 0; k < cells; ++k) {
      total[i][k] = never;
      if (k < s[0] || k > s[1]) {continue;}
      const double y = offset_of(k), least_gap = std::abs(y-m.lateral) - own.contact, gap = least_gap - m.unsure;
      const int side = y > m.lateral ? 1 : -1;
      if (m.beside && side*m.lateral > 0.) {continue;}
      const bool taken = m.who->side && (m.distance < commit || m.who->side*-m.lateral > 0.15);
      if (hold && taken && side != m.who->side) {continue;}
      const double lacks = own.tight - (taken && side == m.who->side ? 0.05 : 0.) - least_gap;
      // People who walk make room themselves, for a robot that keeps close to one wall. People who stand do not.
      if (lacks > (m.beside ? 9. : m.who->standing ? 0. : 0.35)) {continue;}
      const double wall = (std::min(k-s[0], s[1]-k) + 0.5)*cell;
      const double p = std::max(0., own.person-gap)/own.person, w = std::max(0., own.wall-wall)/own.wall;
      const double change = m.who->side && side != m.who->side ? (taken ? 0.6 : 0.3) : 0.;
      const double cost = (lacks > 0. ? 1. + 6.*std::min(lacks, 1.) : 0.) + p*p + 0.8*w*w + change + (taken ? 0. : narrower(side));
      double least = never;
      for (int j = 0; j < cells; ++j) {
        if (i && total[i-1][j] >= never) {continue;}
        if (!i && j != cells/2) {continue;}
        const double shift = std::abs(offset_of(j)-y), need = shift/sideways;
        if (i && shift > 0.10 && m.at-met[i-1].at < between) {continue;}  // beside both of them at once
        const double time = i ? std::max(0., m.at-met[i-1].at-0.5)/cruise : m.when;
        const double step = (i ? total[i-1][j] : 0.) + 0.15*shift + (m.closing > 0. ? 0.4 : 0.08)*std::max(0., need-time);
        if (step < least) {least = step; before[i][k] = j;}
      }
      if (least >= never) {continue;}
      total[i][k] = cost + least;
      any = true;
    }
    if (!any) {result.blocked = i; break;}
    result.blocked = i + 1;
  }
  result.found = result.blocked == met.size();
  if (result.blocked) {
    result.offsets.resize(result.blocked);
    const auto & last = total[result.blocked-1];
    int k = std::min_element(last.begin(), last.end())-last.begin();
    result.cost = last[k];
    for (size_t i = result.blocked; i-- > 0;) {result.offsets[i] = offset_of(k); k = before[i][k];}
  }
  return result;
}

// One control cycle. room: how far the route still goes. open(p): the centre of the robot may be there. free: see escape.hpp.
// occupied(p, alone): the middle of what the LiDAR sees within a step of p, if anything. alone: only if nothing is around it.
template<class Open, class Free, class Occupied>
Result step(
  double now, Point here, double yaw, double speed, const std::vector<Point> & path, double room, const std::vector<v4::Person> & people,
  const v3::Config & cfg, const Config & own, Memory & m, Open open, Free free, Occupied occupied)
{
  Result result;
  if (own.ahead <= 0. || cfg.lateral <= 0.) {return result;}

  // 1. Who is here. Forecasts of single cycles jump, so positions and speeds are smoothed.
  for (const auto & p : people) {
    auto it = std::find_if(m.known.begin(), m.known.end(), [&](const auto & k) {return k.id == p.id;});
    if (it == m.known.end()) {  // a new number for somebody known
      it = std::find_if(m.known.begin(), m.known.end(), [&](const auto & k) {
          return (k.p-p.xy[0]).squared() < 0.4*0.4 && std::none_of(people.begin(), people.end(), [&](const auto & q) {return q.id == k.id;});
        });
    }
    const Point v = p.standing ? Point{} : p.v;
    if (it == m.known.end() || now < it->at || now-it->at > 1. || (it->p-p.xy[0]).squared() > 0.8*0.8) {
      if (it == m.known.end()) {it = m.known.insert(it, Known{});}
      const bool still = v.squared() < 0.3*0.3;
      *it = {p.id, p.xy[0], v, still, still, now, now, now, p.xy[0], 0., it->side};
      continue;
    }
    const double passed = now-it->at;
    const bool slower = v.squared() < it->v.squared();  // notice at once that somebody stops
    it->v = it->v + (v-it->v)*(1.-std::exp(-passed/(slower ? 0.15 : 0.35)));
    it->p = it->p + it->v*passed;
    it->p = it->p + (p.xy[0]-it->p)*(1.-std::exp(-passed/0.25));
    const double limit = it->standing ? 0.35 : 0.22;
    it->standing = it->v.squared() < limit*limit;
    it->id = p.id;
    it->stood = it->standing;
    it->place = it->p;
    it->seen = it->there = it->at = now;
  }
  // The camera does not recognise somebody right in front of it, and the robot turns past them. They are followed on with the
  // LiDAR: at constant velocity, corrected by what it sees there. If it only sees something where they were, they have stopped.
  // Somebody who walked is only followed as a thing of their size that stands alone, or the memory would cling to a wall.
  auto lost = [&](Known & k) {
      if (now < k.seen) {return true;}
      const double passed = now-k.at;
      if (passed <= 0.) {return false;}
      k.at = now;
      k.p = k.p + k.v*passed;
      const std::optional<Point> hit = occupied(k.p, !k.standing);
      if (k.standing) {
        k.p = k.place;
        k.v = {};
        k.there = hit ? now : k.there;
      } else if (hit) {
        const Point off = *hit-k.p;
        k.p = k.p + off*(1.-std::exp(-passed/0.2));
        k.v = (k.v + off*(2.*passed))*std::exp(-passed/2.);
        k.place = k.p;
        k.there = now;
      } else if (now-k.seen > 0.15 && occupied(k.place, true)) {
        k.p = k.place;
        k.v = {};
        k.there = now;
      }
      k.standing = k.v.squared() < 0.22*0.22;
      if (now-k.seen <= 0.3) {return false;}
      const bool near = (k.p-here).squared() < 1.8*1.8;
      return !near || now-k.there > 0.5 || now-k.seen > own.keep;
    };
  for (auto it = m.known.begin(); it != m.known.end();) {it = lost(*it) ? m.known.erase(it) : it + 1;}
  // Everybody passed: from beside the wall back to the middle, still sideways. Turning there first swings the tail into the wall.
  const bool after = m.beside >= 0. && now >= m.beside && now-m.beside < 4. && room > 1.5;
  if ((m.known.empty() && !after) || path.size() < 2 || room < 0.35) {return result;}

  // 2. The corridor.
  // An interruption must not make the robot measure anew right in front of somebody.
  const bool held = m.held >= 0. && now >= m.held && now-m.held < 3. && (path.back()-path.front()).dot(m.axis) > 0.;
  Point guess = held ? m.axis : path.back()-path.front();
  if (guess.squared() < 1.e-4) {return result;}
  guess = guess*(1./escape::length(guess));
  // Not right in front of somebody: the free space around them has its own shape. The corridor does not turn within 1.6 m.
  const bool near = std::any_of(m.known.begin(), m.known.end(), [&](const auto & k) {return (k.p-here).squared() < 1.6*1.6;});
  if (!held || now < m.measured || (now-m.measured > 0.2 && !near)) {
    const Point axis = direction(here, guess, m.known, open);
    m.axis = held ? m.axis*0.7 + axis*0.3 : axis;
    m.axis = m.axis*(1./escape::length(m.axis));
    m.measured = now;
  }
  m.held = now;
  const Point axis = m.axis, left = axis.left();
  if ((path.back()-path.front()).dot(axis) < 0.) {return result;}  // the route turns back
  const auto clear = profile(here, axis, m.known, open);
  const auto s = strip(clear);
  if (s[1] < s[0] || (s[1]-s[0])*cell > own.width) {return result;}

  const double sideways = 0.9*cfg.lateral;

  // 3. Where and when the robot meets each of them.
  std::vector<Meeting> met;
  const double passed = std::max(0., now-m.last);
  m.last = now;
  const double pace = 0.8*cfg.cruise;
  for (auto & k : m.known) {
    const Point d = k.p-here;
    Meeting x;
    x.who = &k;
    x.distance = d.dot(axis);
    x.closing = k.standing ? 0. : std::max(0., -k.v.dot(axis));
    if (x.distance < -0.50 || x.distance > (k.standing ? own.standing : own.ahead) || (!k.standing && k.v.dot(axis) > 0.25)) {continue;}
    x.when = std::max(0., x.distance-0.3)/(pace+x.closing);
    x.at = x.distance - x.closing*x.when;
    double drift = 0.;
    if (!k.standing) {
      const auto p = std::find_if(people.begin(), people.end(), [&](const auto & q) {return q.id == k.id;});
      if (p != people.end()) {
        const int i = std::min<int>(steps, std::lround(x.when/dt));
        drift = std::clamp(0.7*(p->xy[i]-p->xy[0]).dot(left), -0.6, 0.6);
        x.unsure = std::min(0.10, 0.4*std::sqrt(std::max(0., p->spread[i].along(left))));
      }
    }
    k.drift += (drift-k.drift)*(1.-std::exp(-std::min(passed, 0.2)/(k.standing ? 0.15 : 0.5)));
    x.present = d.dot(left);
    x.lateral = x.present + k.drift;
    // Where they meet, as far as the costmap reaches. Somebody just passed is not in the way there.
    const double at = std::clamp(x.at, 0., 1.);
    x.strip = strip(profile(here, axis, m.known, open, at-0.30, at+0.30), x.lateral);
    if (x.strip[1] < x.strip[0] || x.strip[0] > s[1] || x.strip[1] < s[0]) {x.strip = s;}  // they are not in this corridor
    x.beside = std::abs(x.distance) < 0.55 && std::abs(d.dot(left)) > 0.28;
    if (x.beside) {x.strip = s;}
    const double low = offset_of(x.strip[0]), high = offset_of(x.strip[1]);
    if (x.lateral < low-0.40 || x.lateral > high+0.40) {
      if (k.standing) {continue;}  // in a doorway or behind a wall
      x.lateral = std::clamp(x.lateral, low-0.1, high+0.1);  // nobody walks through a wall
    }
    met.push_back(x);
  }
  const double middle = 0.5*(offset_of(s[0]) + offset_of(s[1]));
  if (met.empty()) {
    // Not in front of somebody who comes from behind.
    const bool followed = std::any_of(m.known.begin(), m.known.end(), [&](const auto & k) {
          const double distance = (k.p-here).dot(axis);
          return distance > -3. && distance < 1. && k.v.dot(axis) > 0.2;
        });
    if (!after || followed || std::abs(middle) < 0.08) {m.beside = -1.; return result;}
  } else {
    m.beside = now;
  }
  if (met.size() > 3 || now < m.rest) {return result;}
  std::sort(met.begin(), met.end(), [](const auto & a, const auto & b) {return a.at < b.at;});

  // 4. The gap for each of them, and the motion there.
  // Going back and forth between two sides costs more time than either way. The side taken stays unless it is closed, or the
  // other one better, for a moment.
  auto choice = choose(met, own, cfg.cruise, sideways, true);
  const auto other = choose(met, own, cfg.cruise, sideways, false);
  const bool wrong = other.blocked > choice.blocked || (other.blocked == choice.blocked && other.cost + 0.5 < choice.cost);
  if (!wrong) {m.doubt = -1.;} else if (m.doubt < 0. || now < m.doubt) {m.doubt = now;}
  const double think = other.blocked > choice.blocked || other.cost + 1.5 < choice.cost ? 0.15 : 0.4;
  const bool hesitating = wrong && now-m.doubt < think && choice.blocked == 0;
  if (wrong && now-m.doubt >= think) {choice = other;}
  for (size_t i = 0; i < choice.offsets.size(); ++i) {met[i].who->side = choice.offsets[i] > met[i].lateral ? 1 : -1;}
  if (choice.blocked < met.size() && now-met[choice.blocked].who->seen > (met[choice.blocked].who->stood ? 4.*unseen : unseen)) {
    const uint64_t id = met[choice.blocked].who->id;  // never wait for somebody whom the camera does not find again
    m.known.erase(std::remove_if(m.known.begin(), m.known.end(), [&](const auto & k) {return k.id == id;}), m.known.end());
    return result;
  }
  Reference ref;
  ref.active = ref.passing = ref.escape = ref.squeeze = true;
  ref.face = 3.;
  ref.speed = cfg.cruise;
  double x = 0., y = 0., v = std::clamp(speed, -0.08, cfg.cruise);
  bool waiting = false;
  for (int i = 0; i <= steps; ++i) {
    double target = met.empty() ? middle : choice.offsets.empty() ? 0. : choice.offsets.back(), limit = cfg.cruise;
    bool next = true;
    for (size_t j = 0; j < met.size(); ++j) {
      const auto & p = met[j];
      const bool right_here = p.closing < 0.1;
      const double distance = p.distance - p.closing*i*dt - x;
      // Passed. Turning in behind somebody takes more way than driving on beside them.
      const bool behind = j+1 < choice.offsets.size() && (choice.offsets[j+1] > p.lateral) != (choice.offsets[j] > p.lateral);
      if (distance < (behind ? -0.45 : -0.30)) {continue;}
      if (j >= choice.blocked) {  // no way through here
        limit = std::min(limit, std::max(0., 0.8*(distance-own.standoff)));
        waiting = waiting || (i == 0 && limit < 0.05 && !hesitating);
        break;
      }
      const double wanted = choice.offsets[j], side = wanted > p.lateral ? 1. : -1.;
      const bool nearest = next;
      if (next) {target = wanted; next = false;}
      const double gap = side*(y-p.lateral) - own.contact, most = std::abs(wanted-p.lateral) - own.contact;
      const double need = std::max(0., std::min(own.tight + 0.05, most) - gap);
      if (need > 0.04 && !nearest) {  // first past the one before, but leave room to change sides in front of this one
        limit = std::min(limit, std::max(0., (distance-0.65)/0.6 - p.closing));
      } else if (need > 0.04) {  // be beside them before they are here
        // Too close to them already: a little back while going aside, the camera sees them again and the way round is shorter.
        limit = std::min(limit, right_here && distance < 0.60 && distance > 0. ? -0.08 :
          std::max(0., (distance-0.55)/(need/sideways + 0.2) - p.closing));
      } else if (most < own.tight && !p.who->standing) {  // beside the wall, and not enough: let them come past
        limit = std::min(limit, std::max(0., (distance-0.9)/0.6 - p.closing));
      } else if (gap < 0.2 && std::abs(distance) < 0.6) {limit = std::min(limit, 0.75*cfg.cruise);}
    }
    if (i) {
      v += std::clamp(limit-v, -0.6*dt, 0.6*dt);
      x += v*dt;
      y += std::clamp(target-y, -sideways*dt, sideways*dt);
    } else {ref.offset = target;}
    ref.xy[i] = here + axis*x + left*y;
    ref.direction[i] = axis;
    if (i && i <= 20 && i % 2 == 0 && !free(ref.xy[i], std::atan2(axis.y, axis.x), 0.)) {
      if (x < 0.12 && std::abs(y) < 0.12) {return result;}  // something else is in the way: the other planners look for a way
      for (int j = i; j <= steps; ++j) {ref.xy[j] = ref.xy[i-1]; ref.direction[j] = axis;}
      break;
    }
  }
  ref.speed = v;
  ref.name = waiting ? "STOP" : ref.offset > 0.05 ? "LEFT" : ref.offset < -0.05 ? "RIGHT" : "KEEP";

  // 5. It offers a way and yet the robot does not move: leave it to the others for a while.
  if (!m.recent.empty() && (now < m.recent.back().t || now-m.recent.back().t > 1.)) {m.recent.clear();}
  m.recent.push_back({now, here, yaw});
  while (m.recent.size() > 1 && now-m.recent[1].t >= 5.) {m.recent.pop_front();}
  if (waiting) {
    m.recent.clear();
  } else if (now-m.recent.front().t > 4.9 && escape::length(here-m.recent.front().p) < 0.08) {
    m.recent.clear();
    m.rest = now + 6.;
    return result;
  }
  result.moving = true;
  result.ref = ref;
  result.state = waiting ? "WAIT" : "PASS";
  return result;
}
}  // namespace social_grid::lane
