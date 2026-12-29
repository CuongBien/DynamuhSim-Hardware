#include <iostream>
#include "../src/courtesy.hpp"

#define CHECK(condition) if (!(condition)) {std::cerr << "Failed line " << __LINE__ << ": " #condition "\n"; failed = 1;}
int failed = 0;

using namespace social_grid;
using v3::Point;
using v3::Reference;
using v3::steps;

// One person in 20 scenarios: from p at v, and `astray` of them walk at `other` instead.
v4::Person walker(uint64_t id, Point p, Point v, int astray = 0, Point other = {})
{
  v4::Person person;
  person.id = id;
  person.standing = v.squared() < 0.02;
  for (int s = 0; s < 20; ++s) {
    v3::Curve c;
    for (int i = 0; i <= steps; ++i) {c[i] = p + (s < astray ? other : v)*(i*v3::dt);}
    person.futures.push_back(c);
  }
  return person;
}

std::vector<Point> route(Point from = {0., 0.})
{
  std::vector<Point> path;
  for (int i = 0; i < 80; ++i) {path.push_back(from + Point{.03*i, 0.});}
  return path;
}

v3::Config settings()
{
  v3::Config cfg;
  cfg.cruise = .48;
  cfg.lateral = .25;
  cfg.error = .066;
  cfg.error_growth = .143;
  cfg.near = 1.5;
  cfg.far_confirm = .3;
  cfg.far_speed = .5;
  return cfg;
}

int planning()
{
  const auto cfg = settings();
  const auto path = route();
  const auto anywhere = [](const Reference &) {return true;};
  auto decide = [&](const std::vector<v4::Person> & people, auto clear) {
      v4::Plan plan;
      v4::Memory memory;
      for (int i = 0; i < 12; ++i) {plan = risk::plan(path, .4, people, cfg, 1. + .05*i, memory, clear);}
      return plan;
    };
  CHECK(std::abs(risk::tail_mean(std::vector<double>{0., 0., 0., 1.}, .25) - 1.) < 1e-9);
  CHECK(std::abs(risk::tail_mean(std::vector<double>{0., 0., 0., 1.}, 1.) - .25) < 1e-9);

  CHECK(!decide({}, anywhere).ref.active);
  CHECK(!decide({walker(1, {1.5, 2.5}, {0., 0.})}, anywhere).ref.active);   // far to the side
  CHECK(!decide({walker(1, {-1., 0.}, {-.6, 0.})}, anywhere).ref.active);   // behind and leaving
  CHECK(!decide({walker(1, {2.2, 2.}, {0., .2}, 1, {-.4, -.8})}, anywhere).ref.active);  // one scenario of 20 meets

  const auto meeting = decide({walker(1, {2., .1}, {-.6, 0.})}, anywhere);
  CHECK(meeting.ref.active && meeting.risk > cfg.near_harm && meeting.after < .7*meeting.risk);

  // A plan needs free space on its side. Nothing free: brake on the spot.
  const auto right = decide({walker(1, {1.3, 0.}, {0., 0.})}, [](const Reference & r) {return r.offset <= 0.;});
  CHECK(right.ref.active && right.ref.offset <= 0.);
  const auto nowhere = decide({walker(1, {1., 0.}, {-.6, 0.})}, [](const Reference &) {return false;});
  CHECK(nowhere.ref.active && nowhere.ref.offset == 0. && nowhere.ref.speed <= 1e-6);

  // The same contact is worse at a higher closing speed, and worse for a robot that drives into it.
  const auto fast = walker(1, {1.2, 0.}, {-1.2, 0.}), slow = walker(1, {1.2, 0.}, {-.5, 0.});
  v3::Curve stand;
  stand.fill({0., 0.});
  const auto drive = v3::trial(path, .4, .48, 0., cfg, 0.).xy;
  const auto of = [&](const v3::Curve & c, const v4::Person & p) {return risk::assess(c, risk::scene_of({p}, cfg, c[0])).total();};
  CHECK(of(drive, fast) > of(drive, slow));
  CHECK(of(drive, fast) > of(stand, fast));

  // Later knowledge can only help: planning for each scenario costs at most as much as one plan for all.
  const auto scene = risk::scene_of({walker(1, {2.4, .35}, {-.4, 0.}, 10, {-.4, -.25})}, cfg, path[0]);
  const auto ref = v3::trial(path, .4, .48, 0., cfg, 0.);
  const auto risk = risk::assess(ref.xy, scene);
  CHECK(risk.far > .02 && risk::with_recourse(ref, risk, path, .4, scene, cfg, false, 0., anywhere) < risk.far);

  // Two people standing together are a group: not between them, though there is just enough room.
  const auto two = decide({walker(1, {1.6, .7}, {0., 0.}), walker(2, {1.6, -.7}, {0., 0.})}, anywhere);
  CHECK(two.grouped);

  // Near people a rollout costs more than away from them.
  const std::vector<v4::Person> ahead{walker(1, {1., 0.}, {0., 0.})};
  const auto crowd = risk::crowd(meeting.ref, ahead, cfg);
  const auto cost = [&](double side) {
      return risk::penalty(meeting.ref, crowd, cfg, 1.75, [&](double t) {return Point{.45*t, side*t};}, 12.);
    };
  auto alone = risk::crowd(meeting.ref, {}, cfg);
  const auto plain = risk::penalty(meeting.ref, alone, cfg, 1.75, [&](double t) {return Point{.45*t, 0.};}, 12.);
  CHECK(cost(0.) > plain + 1.);
  return 0;
}

struct Box {double x0, x1, y0, y1;};

// A round robot of 0.2 m between boxes. Follows a way out exactly, and otherwise stands: MPPI is stuck here.
struct Robot
{
  std::vector<Box> walls;
  v3::Config cfg = settings();
  escape::Config own;
  escape::Memory memory;
  Point here{0., 0.};
  double now = 10.;
  bool touched = false;
  std::string seen;

  Robot() {own.after = 2.5;}
  bool free(Point p, double margin) const
  {
    for (const auto & b : walls) {
      const Point d = p - Point{std::clamp(p.x, b.x0, b.x1), std::clamp(p.y, b.y0, b.y1)};
      if (d.squared() < (.2+margin)*(.2+margin)) {return false;}
    }
    return true;
  }
  escape::Result cycle(const std::vector<v4::Person> & people = {}, double room = 3.)
  {
    const auto r = escape::step(now, here, 0., route({here.x, 0.}), here.y, room, people, cfg, own, memory,
        [this](Point p, double, double margin) {return free(p, margin);});
    if (r.moving) {here = here + (r.ref.xy[1]-r.ref.xy[0])*.5;}
    touched = touched || !free(here, 0.);
    if (!r.state.empty() && seen.find(r.state + " ") == std::string::npos) {seen += r.state + " ";}
    now += .05;
    return r;
  }
  ~Robot() {if (std::getenv("SHOW")) {std::cerr << "robot at " << here.x << " " << here.y << " after " << now-10. << " s: " << seen << "\n";}}
  void run(double seconds, const std::vector<v4::Person> & people = {}) {for (double t = 0.; t < seconds; t += .05) {cycle(people);}}
  bool did(const std::string & name) const {return seen.find(name + " ") != std::string::npos;}
};

int escaping()
{
  {  // switched off, and off by default
    Robot r;
    r.own = {};
    r.walls = {{.35, .6, -.3, .3}};
    r.run(20.);
    CHECK(r.seen.empty() && r.here.squared() == 0.);
  }
  {  // a box ahead: after 2.5 s, not before, it moves aside and touches nothing
    Robot r;
    r.walls = {{.35, .6, -.3, .3}};
    r.run(2.4);
    CHECK(r.seen.empty());
    r.run(15.);
    CHECK(!r.touched && std::abs(r.here.y) > .15 && (r.did("SIDE_LEFT") || r.did("SIDE_RIGHT") || r.did("GO_LEFT") || r.did("GO_RIGHT")));
  }
  {  // walls all around: it stands, whatever happens
    Robot r;
    r.walls = {{.3, .5, -1., 1.}, {-.5, -.3, -1., 1.}, {-1., 1., .3, .5}, {-1., 1., -.5, -.3}};
    r.run(40.);
    CHECK(r.seen == "HOLD " && r.here.squared() == 0. && !r.touched);
  }
  {  // a dead end it never drove into: free space behind is no reason to reverse blindly
    Robot r;
    r.walls = {{.3, .5, -1., 1.}, {-3., 1., .3, .5}, {-3., 1., -.5, -.3}};
    r.run(20.);
    CHECK(!r.did("BACK") && r.here.squared() == 0.);
  }
  {  // stepping back stays on its own tracks and ends within most_back
    Robot r;
    r.walls = {{.3, .5, -1., 1.}, {-1., 1., .3, .5}, {-1., 1., -.5, -.3}};
    r.here = {-.8, 0.};
    while (r.here.x < 0.) {r.cycle(); r.here.x = std::min(0., r.here.x + .02);}
    double least = 0.;
    const std::vector<v4::Person> person{walker(1, {.6, 0.}, {0., 0.})};
    for (int i = 0; i < 300; ++i) {r.cycle(person); least = std::min(least, r.here.x);}
    CHECK(!r.touched && least >= -r.own.tries*r.own.most_back - .05 && std::abs(r.here.y) < 1e-9);
  }
  {  // something appears on the way out: it stops within one cycle
    Robot r;
    r.walls = {{.35, .6, -.3, .3}};
    for (int i = 0; i < 400 && std::abs(r.here.y) < .06; ++i) {r.cycle();}
    CHECK(std::abs(r.here.y) >= .06);
    const double side = r.here.y > 0. ? 1. : -1., y = r.here.y;
    r.walls.push_back({-1., 1., side > 0. ? y+.23 : y-.6, side > 0. ? y+.6 : y-.23});
    const auto next = r.cycle();
    CHECK(!next.moving || (r.here.y-y)*side <= 0.);
    r.run(20.);
    CHECK(!r.touched);
  }
  {  // never towards somebody who comes past on that side
    Robot r;
    r.walls = {{.35, .6, -.6, .6}, {-2., 2., -.6, -.35}};
    bool towards = false;
    for (int i = 0; i < 120; ++i) {
      const double y = r.here.y;
      r.cycle({walker(1, {.3, .75}, {-.05, 0.})});
      towards = towards || r.here.y > y + 1e-6;
    }
    CHECK(!towards && !r.touched);
  }
  {  // somebody blocks the way and is about to leave: wait for them
    Robot r;
    r.walls = {{-1., 3., .3, .5}, {-1., 3., -.5, -.3}};
    const std::vector<v4::Person> person{walker(1, {.75, 0.}, {.5, 0.})};
    r.run(4., person);
    CHECK(!r.did("BACK") && !r.did("SIDE_LEFT") && !r.did("SIDE_RIGHT"));
  }
  {  // progress, or the goal, is never stuck
    Robot r;
    for (int i = 0; i < 200; ++i) {r.cycle(); r.here.x += .01;}
    CHECK(r.seen.empty());
    Robot goal;
    for (int i = 0; i < 200; ++i) {goal.cycle({}, .2);}
    CHECK(goal.seen.empty());
  }
  {  // a limited number of attempts at one place, then rest
    Robot r;
    r.walls = {{.35, .6, -3., 3.}};
    int starts = 0;
    bool before = false;
    for (int i = 0; i < 600; ++i) {const bool moving = r.cycle().moving; starts += moving && !before; before = moving;}
    CHECK(!r.touched && starts <= 2*r.own.tries);
  }
  return 0;
}

// Twelve people in three lanes come towards a robot in a corridor from y -1.6 to 1.6.
struct Stream
{
  v3::Config cfg = settings();
  courtesy::Config own;
  escape::Config way;
  courtesy::Memory memory;
  v4::Memory plans;
  Point here{0., 0.};
  double now = 10., first;
  std::vector<double> lanes{-.9, -.1, .7};
  int people = 12;
  bool moved_near_somebody = false;

  explicit Stream(double distance) : first(distance) {own.crowd = 2.;}
  Point at(int k, double t) const {return {first + 1.*(k/3) - 1.*t, lanes[k % 3]};}
  courtesy::Result cycle()
  {
    std::vector<v4::Person> all;
    const double t = now-10.;
    for (int k = 0; k < people; ++k) {
      if (at(k, t).x > here.x - 2.) {all.push_back(walker(k+1, at(k, t), {-1., 0.}, 6, {-1., .05}));}
    }
    const auto path = route({here.x, 0.});
    const auto plan = risk::plan(path, .3, all, cfg, now, plans, [this](const Reference & ref) {return std::abs(ref.offset) < 1.4;}, here.y);
    const auto r = courtesy::step(now, here, 0., path, here.y, plan, all, cfg, own, way, memory,
        [](Point p, double, double margin) {return std::abs(p.y) < 1.6-.13-margin;});
    if (r.moving) {
      const Point before = here;
      here = here + (r.ref.xy[1]-r.ref.xy[0])*.5;
      for (int k = 0; k < people; ++k) {
        moved_near_somebody = moved_near_somebody || ((here-before).squared() > 1e-8 && (at(k, t)-here).squared() < .35*.35);
      }
    }
    now += .05;
    return r;
  }
};

int crowding()
{
  {  // off by default
    Stream s(4.5);
    s.own = {};
    for (int i = 0; i < 20; ++i) {CHECK(!s.cycle().moving);}
  }
  {  // room at the side: go there before they come, stand, and on again only when all of them are through
    Stream s(4.8);
    s.lanes = {-.35, .4, 1.15};
    double until = 0.;
    for (int i = 0; i < 220; ++i) {if (s.cycle().moving) {until = s.now-10.;}}
    double last = -9.;
    for (int k = 0; k < 12; ++k) {if (k % 3 < 2) {last = std::max(last, s.at(k, until).x);}}  // the third lane passes well clear
    if (std::getenv("SHOW")) {std::cerr << "aside at y " << s.here.y << " until " << until << " s, last one at x " << last << "\n";}
    CHECK(s.here.y < -.7 && !s.moved_near_somebody);
    CHECK(until > 5. && until < 14. && last < s.here.x + 1.);
  }
  for (double distance : {1.8, 4.}) {  // no time to cross their lanes: not a sidestep that ends half way in one of them
    Stream s(distance);
    for (int i = 0; i < 220; ++i) {CHECK(!s.cycle().moving);}
  }
  {  // one or two people are no stream
    for (int n : {1, 2}) {
      Stream s(4.);
      s.people = n;
      for (int i = 0; i < 80; ++i) {CHECK(!s.cycle().moving);}
    }
  }
  {  // a group that stands and talks does not go away
    Stream s(1.5);
    std::vector<v4::Person> group;
    for (int k = 0; k < 4; ++k) {group.push_back(walker(k+1, {1.5, -.6+.4*k}, {0., 0.}));}
    for (int i = 0; i < 40; ++i) {
      const auto plan = risk::plan(route(), .3, group, s.cfg, s.now, s.plans, [](const Reference &) {return true;}, 0.);
      CHECK(!courtesy::step(s.now += .05, s.here, 0., route(), 0., plan, group, s.cfg, s.own, s.way, s.memory,
        [](Point, double, double) {return true;}).moving);
    }
  }
  {  // the place that is least in the way, not simply the one at the wall
    const std::vector<v4::Person> person{walker(1, {3., -.9}, {-1., 0.})};
    CHECK(courtesy::in_the_way({0., -.9}, person, .65) > .95);
    CHECK(courtesy::in_the_way({0., -.4}, person, .65) < .1 && courtesy::in_the_way({0., .2}, person, .65) == 0.);
  }
  return 0;
}

// Without an argument everything, with one only that part.
int main(int argc, char ** argv)
{
  const std::string part = argc > 1 ? argv[1] : "";
  if (part.empty() || part == "planning") {planning();}
  if (part.empty() || part == "escaping") {escaping();}
  if (part.empty() || part == "crowding") {crowding();}
  return failed;
}
