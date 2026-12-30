// The corridor pass of lane.hpp in a closed loop: a point robot that drives as proposed, and people with their own mind.
#include "../src/lane.hpp"
#include <cstdio>
#include <cstdlib>
#include <functional>

namespace lane = social_grid::lane;
namespace v3 = social_grid::v3;
namespace v4 = social_grid::v4;
using v3::Point;

#define CHECK(x) do {if (!(x)) {std::printf("%s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1);}} while (0)

struct Walker
{
  Point p, v;
  double stops = 0.;                     // this close to the robot, 0: never
  std::function<void(Walker &, double, Point)> mind = nullptr;  // called with the time and the place of the robot
};

struct Run
{
  double half = 0.885;                   // of the corridor, metres
  double start = 0., blind = 0.;         // y of the robot, and the camera recognises nobody closer than blind
  double sight = 9.;                     // nor anybody farther than this
  bool lidar = true;                     // sees people at any distance
  double bend = 0.;                      // the route leaves the middle, around somebody
  bool walls = false;                    // it also takes the wall for somebody
  double noise = 0.;                     // every seventh forecast points this far aside
  double astray = 0.;  // m/s, how fast forecasts of people more than 4.5 m away turn aside
  lane::Config own{};
  // results
  std::vector<std::array<double, 4>> way;  // t, x, y, distance to the first person along the corridor
  double least = 1.e9, stood = 0., slowest = 1.e9;
  int turns = 0, waited = 0;
  bool ever = false, passed = false;

  double aside(double distance) const    // from the line of the corridor when the first person is this far away
  {
    for (const auto & w : way) {if (w[3] <= distance) {return w[2];}}
    return way.back()[2];
  }

  void go(std::vector<Walker> people, double seconds = 45., double goal = 9.)
  {
    v3::Config cfg;
    cfg.cruise = 0.30;
    cfg.lateral = 0.18;
    lane::Memory m;
    Point here{0., start};
    double speed = 0.;
    int side = 0, k = 0;
    for (double t = 1.; t < seconds && here.x < goal; t += 0.05, ++k) {
      std::vector<v4::Person> seen;
      for (size_t i = 0; i < people.size(); ++i) {
        auto & w = people[i];
        if (w.stops > 0. && w.p.x-here.x < w.stops) {w.v = {};}
        if (w.mind) {w.mind(w, t, here);}
        w.p = w.p + w.v*0.05;
        const Point d = w.p-here;
        const double far = std::sqrt(d.squared());
        least = std::min(least, far);
        if (d.x < 0.3 || far < blind || far > sight) {continue;}  // out of the picture
        v4::Person p;
        p.id = i + 1;
        p.v = w.v;
        if (noise > 0. && (k + i) % 7 == 0) {p.v = p.v + Point{0., (k / 7) % 2 ? noise : -noise};}
        p.standing = p.v.squared() < 0.15*0.15;
        for (int s = 0; s <= v3::steps; ++s) {
          p.xy[s] = w.p + (p.v + Point{0., d.x > 4.5 ? astray : 0.})*(s*v3::dt);
          p.spread[s] = {0.002 + 0.02*s*v3::dt, 0., 0.002 + 0.02*s*v3::dt};
        }
        seen.push_back(p);
      }
      const double wall = half-0.12;
      auto open = [&](Point p) {
          return std::abs(p.y) < wall && std::none_of(people.begin(), people.end(), [&](const auto & w) {return (w.p-p).squared() < 0.29*0.29;});
        };
      auto occupied = [&](Point p, bool alone) -> std::optional<Point> {
          if (!alone && walls && std::abs(p.y) > half-0.3) {return Point{p.x, p.y > 0. ? half : -half};}
          for (const auto & w : people) {if (lidar && (w.p-p).squared() < 0.40*0.40) {return w.p;}}
          return std::nullopt;
        };
      const std::vector<Point> path{here, {here.x+1., bend}, {here.x+2.5, bend*2.}};
      const auto r = lane::step(t, here, 0., speed, path, goal+1.-here.x, seen, cfg, own, m, open, [&](Point p, double, double) {return open(p);}, occupied);
      Point move{std::min(0.30, speed + 0.05), std::clamp(-here.y, -0.01, 0.01)};  // the route is in the middle
      if (r.moving) {
        CHECK(r.ref.active && r.ref.escape && (r.state == "PASS" || r.state == "WAIT"));
        move = (r.ref.xy[2]-r.ref.xy[0])*(0.5/v3::dt);
        move = {std::clamp(move.x, -0.12, 0.30), std::clamp(move.y, -0.18, 0.18)};  // the corridor may be measured a little askew
        ever = true;
        waited += r.state == "WAIT";
        // Going back to the middle after them is no change of mind.
        const bool ahead = std::any_of(people.begin(), people.end(), [&](const auto & w) {return w.p.x > here.x-0.45;});
        const int now = !ahead ? side : r.ref.offset > 0.1 ? 1 : r.ref.offset < -0.1 ? -1 : side;
        turns += side && now != side;
        side = now;
      }
      CHECK(std::isfinite(move.x) && std::isfinite(move.y) && std::abs(move.y) <= 0.1801 && move.x <= 0.3001 && move.x >= -0.1201);
      slowest = std::min(slowest, move.x);
      stood += move.squared() < 0.03*0.03 ? 0.05 : 0.;
      speed = move.x;
      here = here + move*0.05;
      CHECK(std::abs(here.y) < wall + 0.01);
      way.push_back({t, here.x, here.y, people.empty() ? 99. : people[0].p.x-here.x});
    }
    passed = here.x >= goal;
  }
};

int main()
{
  const double body = 0.36;  // centre to centre when they touch
  lane::Config on;
  on.ahead = 6.;
  {  // switched off it never says anything
    Run r;
    r.go({{{7., 0.}, {-1., 0.}}}, 3.);
    CHECK(!r.ever && lane::Config{}.valid());
  }
  for (const double noise : {0., 0.35}) {
    for (const double stops : {0., 0.8, 1.2}) {  // face to face in the middle: aside long before they are here, and one side only
      Run r;
      r.own = on;
      r.noise = noise;
      r.go({{{7., 0.}, {-1., 0.}, stops}});
      std::printf("middle, noise %.2f, stops %.1f: aside at 3 m %.2f, 2 m %.2f, 1.5 m %.2f, least %.2f, stood %.1f s, turns %d\n",
        noise, stops, r.aside(3.), r.aside(2.), r.aside(1.5), r.least, r.stood, r.turns);
      CHECK(r.passed && std::abs(r.aside(2.)) > 0.40 && r.least > body + 0.08 && r.turns == 0 && r.stood < 1.5);
      if (stops > 0.) {CHECK(std::abs(r.aside(-1.6)) < 0.20);}  // and back in the middle after them, not on along the wall
    }
  }
  for (const double side : {-1., 1.}) {
    {  // somebody walks nearer to one wall: the other side has more room
      Run r;
      r.own = on;
      r.go({{{7., 0.2*side}, {-1., 0.}}});
      CHECK(r.passed && side*r.aside(2.) < -0.25 && r.turns == 0 && r.least > body + 0.2);
    }
    {  // the same, and from far away the forecast says that they cross to the other side
      Run r;
      r.own = on;
      r.astray = -0.15*side;  // as measured with JMID
      r.go({{{7., 0.16*side}, {-1., 0.}}});
      std::printf("forecast astray to %+.0f: aside at 2 m %.2f, least %.2f, turns %d\n", -side, r.aside(2.), r.least, r.turns);
      CHECK(r.passed && side*r.aside(2.) < -0.25 && r.turns <= 1 && r.least > body + 0.15);  // one change of mind, 5 m away
    }
    {  // they step aside themselves, 3.5 m away: the robot takes the side they leave
      Run r;
      r.own = on;
      r.go({{{8., 0.}, {-1., 0.}, 0., [&](Walker & w, double, Point robot) {
              w.v.y = w.p.x-robot.x < 3.5 ? std::clamp(1.5*(0.5*side-w.p.y), -0.5, 0.5) : 0.;
            }}});
      std::printf("yields to %+.0f: least %.2f, stood %.1f s, turns %d\n", side, r.least, r.stood, r.turns);
      CHECK(r.passed && r.way.size() > 0 && r.least > body + 0.1 && r.turns <= 1 && r.stood < 1.5);
    }
    {  // close to a standing person already, and right in front of them: a little back, aside, and past them
      Run r;
      r.own = on;
      r.start = 0.02*side;
      r.go({{{0.48, 0.}, {}}});
      std::printf("too close: least %.2f, slowest %.2f, stood %.1f s\n", r.least, r.slowest, r.stood);
      CHECK(r.passed && r.least > body && r.slowest < -0.02 && r.stood < 1.5);
    }
  }
  {  // the camera recognises nobody closer than 1.1 m. The LiDAR still sees something there: nothing changes
    Run r;
    r.own = on;
    r.blind = 1.1;
    r.go({{{4., 0.}, {}}});
    CHECK(r.passed && r.least > body + 0.08 && r.turns == 0 && r.stood < 1.);
    for (const double stops : {0., 0.8}) {  // the same with somebody who walks up, past the robot or until they stand there
      Run w;
      w.own = on;
      w.blind = 1.6;
      w.go({{{7., 0.}, {-1., 0.}, stops}});
      std::printf("lost at 1.6 m, stops %.1f: least %.2f, stood %.1f s, turns %d\n", stops, w.least, w.stood, w.turns);
      CHECK(w.passed && w.least > body + 0.08 && w.turns == 0 && w.stood < 1.);
    }
    Run gone;  // somebody who left is forgotten
    gone.own = on;
    gone.go({{{2.5, 0.}, {}, 0., [](Walker & w, double t, Point) {if (t > 4.) {w.p = {-50., 0.};}}}}, 7.);
    CHECK(gone.ever && gone.way.back()[1] > 1.2 && gone.stood < 1.);
  }
  for (const double y : {-0.2, 0., 0.2}) {  // first seen 1.5 m away, coming out of a door or recognised late: aside at once
    Run r;
    r.own = on;
    r.sight = 1.5;
    r.go({{{7., y}, {-1., 0.}, 0.7}});
    std::printf("seen at 1.5 m, y %+.1f: least %.2f, stood %.1f s, turns %d\n", y, r.least, r.stood, r.turns);
    CHECK(r.passed && r.least > body + 0.05 && r.turns == 0 && r.stood < 1.5);
  }
  {  // somebody lost beside the wall, where the LiDAR goes on seeing something: no waiting for a ghost
    Run r;
    r.own = on;
    r.walls = true;
    r.go({{{4., -0.33}, {}}, {{4., 0.33}, {}, 0., [](Walker & w, double t, Point) {
            w.v = t > 12. && w.p.y > -0.6 ? Point{0.5, -0.6} : Point{};
            if (t > 15.) {w.p = {-50., 0.};}
          }}});
    std::printf("ghost: least %.2f, stood %.1f s, waited %.1f s\n", r.least, r.stood, r.waited*0.05);
    CHECK(r.passed && r.least > body && r.stood < 8.);
  }
  for (const double bend : {-0.35, 0.35}) {  // a route that already bends around them does not turn the corridor
    Run r;
    r.own = on;
    r.bend = bend;
    r.blind = 0.7;
    r.go({{{3., 0.}, {}}});
    std::printf("route bends %+.2f: least %.2f, stood %.1f s, turns %d\n", bend, r.least, r.stood, r.turns);
    CHECK(r.passed && r.least > body + 0.08 && r.turns == 0 && r.stood < 1.);
  }
  {  // one after the other, on different sides: between them
    Run r;
    r.own = on;
    r.go({{{4., -0.25}, {}}, {{5.4, 0.25}, {}}}, 40.);
    std::printf("two in a row: least %.2f, stood %.1f s, turns %d\n", r.least, r.stood, r.turns);
    CHECK(r.passed && r.least > body + 0.05 && r.stood < 2.);
  }
  {  // shoulder to shoulder there is no way: wait at a distance, and go when one of them makes room
    Run r;
    r.own = on;
    r.go({{{4., -0.33}, {}}, {{4., 0.33}, {}, 0., [](Walker & w, double t, Point) {w.v.x = t > 20. && w.p.x < 6.5 ? 0.7 : 0.;}}}, 60.);
    std::printf("two abreast: least %.2f, waited %.1f s\n", r.least, r.waited*0.05);
    CHECK(r.waited > 60 && r.passed);
    double nearest = 9.;
    for (const auto & w : r.way) {if (w[0] < 20.) {nearest = std::min(nearest, w[3]);}}
    CHECK(nearest > 0.8);
  }
  {  // not a corridor: left to the other planners
    Run r;
    r.own = on;
    r.half = 3.;
    r.go({{{5., 0.}, {-0.3, 0.}}}, 5.);
    CHECK(!r.ever);
  }
  {  // nobody there
    Run r;
    r.own = on;
    r.go({});
    CHECK(!r.ever && r.passed);
  }
  lane::Config bad;
  bad.ahead = 20.;
  CHECK(!bad.valid());
  std::puts("lane ok");
}
