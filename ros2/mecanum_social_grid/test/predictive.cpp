#include <iostream>
#include <string>
#include "../src/predictive.hpp"

#define CHECK(condition) if (!(condition)) {std::cerr << "Failed line " << __LINE__ << ": " #condition "\n"; return 1;}

using namespace social_grid::v3;
using social_grid::Grid;

Grid scene(double x, double y, double vx, double vy)
{
  Grid g;
  g.forecasts.resize(1);
  auto & f = g.forecasts.front();
  f.id = 7;
  f.vx = vx;
  f.vy = vy;
  f.x.fill(x);
  f.y.fill(y);  // network misses the turn
  return g;
}

// A person walking at (0, .5) m/s towards the route. The model bends smoothly to velocity w over 0.5 s.
Grid bending(double y, double wx, double wy, double x = 1.2)
{
  auto g = scene(x, y, 0., .5);
  auto & f = g.forecasts.front();
  for (int k = 1; k < 13; ++k) {
    const double u = std::min(1., (k-.5)/5.);
    f.x[k] = f.x[k-1] + .1*u*wx;
    f.y[k] = f.y[k-1] + .1*((1.-u)*.5 + u*wy);
  }
  return g;
}

bool same(const Reference & a, const Reference & b)
{
  return a.active == b.active && a.speed == b.speed && a.offset == b.offset && a.passing == b.passing &&
         a.nominal.id == b.nominal.id && a.nominal.neural == b.nominal.neural && a.nominal.ttc == b.nominal.ttc &&
         a.nominal.tcpa == b.nominal.tcpa && a.nominal.distance == b.nominal.distance;
}

// Ablation E3: the model may overrule the straight line, only beyond its own 1.2 s.
int check_model_veto(const std::vector<Point> & path, const Config & cfg)
{
  auto clear = [](const Reference &) {return true;};
  auto decide = [&](const Grid & g, bool veto) {
      Memory memory;
      return plan(path, .4, hypotheses(g, .15, veto), cfg, 1., memory, clear);
    };
  // The person turns away and the model says so. The straight line alone makes the robot yield.
  for (double wx : {-.5, .5}) {
    const auto turned = bending(-1.5, wx, -.2);
    const auto old = decide(turned, false);
    CHECK(old.active && !old.nominal.neural && old.nominal.ttc > 1.05);
    CHECK(std::string(old.action()) == "YIELD" || std::string(old.action()) == "STOP");
    CHECK(!decide(turned, true).active);
    // The rollouts are not charged for that line either, whatever the reference is.
    const auto on = hypotheses(turned, .15, true), off = hypotheses(turned, .15, false);
    auto straight = [](double t) {return Point{.06+.4*t, 0.};};
    CHECK(penalty(old, on, cfg, 1.75, straight) < penalty(old, off, cfg, 1.75, straight));
  }
  // Must still react, exactly as before: a real crossing, whether the model follows it, sees nothing or stands still.
  auto agrees = bending(-1.5, 0., .5), missing = scene(1.2, -1.5, 0., .5), standing = scene(1., .29, 0., 0.);
  auto slightly = bending(-1.5, .15, .45), slow = bending(-1.5, .1, 0.);
  for (const auto & g : {agrees, missing, standing, slightly, slow}) {
    CHECK(decide(g, true).active && same(decide(g, true), decide(g, false)));
  }
  // A turn that still ends on the route, and a conflict inside the first 1.2 s.
  CHECK(decide(bending(-1.5, -.35, .4), true).active);
  auto near = bending(-.8, .5, -.2, .8);
  CHECK(decide(near, false).nominal.ttc < 1. && decide(near, true).active);
  // One person turning away does not hide another who crosses.
  auto two = bending(-1.5, .5, -.2);
  two.forecasts.push_back(missing.forecasts.front());
  two.forecasts.back().id = 8;
  CHECK(decide(two, true).active && decide(two, true).nominal.id == 8);
  return 0;
}

int main()
{
  const std::vector<Point> path{{0.06, 0.}, {1.56, 0.}};
  Config cfg;
  cfg.cruise = 0.4;
  Memory memory;
  auto clear = [](const Reference &) {return true;};
  CHECK(check_model_veto(path, cfg) == 0);
  auto crossing = scene(1.2, -1.5, 0., .5);
  auto people = hypotheses(crossing, .15);
  CHECK(people.size() == 2 && people[1].last == 10);
  auto decision = plan(path, .4, people, cfg, 10., memory, clear);
  auto c = decision.nominal;
  CHECK(decision.active && decision.speed > 0 && decision.speed < .2 && decision.offset == 0.);
  CHECK(c.id == 7 && !c.neural && std::abs(c.tcpa-2.85) < 1.e-5 && c.distance < 1.e-5);
  CHECK(std::abs(c.ttc-(2.85-.65/std::hypot(.4, .5))) < 1.e-5);
  auto straight = [](double t) {return Point{.06+.4*t, 0.};};
  auto slow = [](double t) {return Point{.06+.4*t-.2*std::max(0.,t-.1), 0.};};
  const double straight_cost = 6.*penalty(decision, people, cfg, 1.75, straight);
  const double slow_cost = 6.*penalty(decision, people, cfg, 1.75, slow);
  std::cout << "Additional cost straight " << straight_cost << " slow " << slow_cost << "\n";
  CHECK(straight_cost > slow_cost + 4.);  // outweigh PathFollow's progress advantage
  CHECK(!plan(path, .4, hypotheses(scene(1.2,-1.5,0.,-.5), .15), cfg, 11., memory, clear).active);
  CHECK(!plan(path, .4, hypotheses(scene(1.2,-.25,0.,.5), .15), cfg, 12., memory, clear).active);
  CHECK(!plan({{.06,0.},{.3,0.},{.3,1.}}, .4, people, cfg, 13., memory, clear).active);
  CHECK(!plan({{.06,0.},{.3,0.}}, .4, people, cfg, 14., memory, clear).active);
  CHECK(!plan(path,.4,{},cfg,15.,memory,clear).active && !memory.id);
  CHECK(plan(path,.4,hypotheses(scene(.70,0.,0.,0.),0.),cfg,15.5,memory,clear).speed == 0.);
  auto moving = scene(1.0, .29, 0., 0.);
  auto obstacle = hypotheses(moving, 0.);
  CHECK(plan(path,.4,obstacle,cfg,16.,memory,clear).speed <= .1);
  cfg.lateral = .2;
  auto side = plan(path,.4,obstacle,cfg,17.,memory,clear);
  CHECK(side.offset < 0.);
  auto blocked = plan(path,.4,obstacle,cfg,17.1,memory,[](const auto &) {return false;});
  CHECK(blocked.active && blocked.speed <= .1 && !blocked.offset);
  auto other = hypotheses(scene(1.0,-.29,0.,0.), 0.);
  CHECK(!plan(path,.4,other,cfg,17.2,memory,clear).offset);
  CHECK(plan(path,.4,other,cfg,18.,memory,clear).offset > 0.);
  obstacle.insert(obstacle.end(), other.begin(), other.end());
  CHECK(!plan(path,.4,obstacle,cfg,19.,memory,clear).offset);
  auto edge = hypotheses(scene(1.,.67,0.,0.),0.);
  CHECK(plan(path,.4,edge,cfg,19.2,memory,clear).active);
  CHECK(!plan(path,.4,edge,cfg,19.4,memory,clear).active);
  // A person standing on the route: go around instead of waiting forever.
  cfg.lateral = .25;
  auto standing = hypotheses(scene(1.15,0.,0.,0.), 0.);
  memory = {};
  auto around = plan(path,.2,standing,cfg,19.6,memory,clear);
  CHECK(around.active && std::abs(around.offset) > cfg.radius);
  // Already beside the route: keep that side, do not alternate.
  for (double start : {.2, -.2}) {
    memory = {};
    CHECK(plan(path,.2,standing,cfg,19.6,memory,clear,start).offset*start > 0.);
  }
  // Narrow route: only a standing person may be passed at the reduced separation.
  auto narrow = [](const Reference & r) {return std::abs(r.offset) < .55;};
  memory = {};
  auto squeeze = plan(path,.2,standing,cfg,19.6,memory,narrow);
  CHECK(squeeze.squeeze && squeeze.offset && std::abs(squeeze.offset) < .55 && fits(squeeze.xy, standing, 9., cfg.passing));
  // Someone else walking keeps the full separation.
  auto mixed = standing;
  for (const auto & p : hypotheses(scene(1.2,-1.5,0.,.5), 0.)) {mixed.push_back(p); mixed.back().id = 8;}
  memory = {};
  auto careful = plan(path,.2,mixed,cfg,19.6,memory,narrow);
  CHECK(!careful.passing || fits(careful.xy, mixed, cfg.radius, cfg.passing));
  memory = {};
  CHECK(!plan(path,.2,hypotheses(scene(1.8,0.,-.4,0.), 0.),cfg,19.6,memory,narrow).offset);
  // The route already leads around them: continue slowly along it, DiffDrive included.
  const auto beside = hypotheses(scene(1.0,.5,0.,0.), 0.);
  cfg.lateral = 0.;
  memory = {};
  auto along = plan(path,.2,beside,cfg,19.6,memory,clear);
  CHECK(along.active && along.speed > cfg.cruise*.25 && !along.offset);
  cfg.lateral = .25;
  // The reference starts at the robot and returns to the route gradually.
  auto back = trial(path,.2,.2,0.,cfg,.3);
  CHECK(std::abs(back.xy[0].y-.3) < 1.e-9 && std::abs(back.xy[1].y-.275) < 1.e-9 && back.xy[steps].y == 0.);
  auto nn = scene(.8,1.,0.,0.);
  for (size_t k=0; k<13; ++k) {nn.forecasts[0].y[k] = 1.-.1*k;}
  CHECK(plan(path,.4,hypotheses(nn,.0),cfg,20.,memory,clear).nominal.neural);
  nn.forecasts[0].vx = NAN;
  CHECK(hypotheses(nn,0.).empty());
  CHECK(hypotheses(crossing,-.1).empty() && hypotheses(crossing,.61).empty());
  crossing.step_ns = 400000000;
  CHECK(hypotheses(crossing,0.).empty());
  return 0;
}
