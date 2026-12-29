#include <iostream>
#include "../src/social_v4.hpp"

#define CHECK(condition) if (!(condition)) {std::cerr << "Failed line " << __LINE__ << ": " #condition "\n"; return 1;}

using namespace social_grid::v4;
using social_grid::Grid;

// Straight forecast with a position error growing by `grow` metres per second.
Grid scene(double x, double y, double vx, double vy, double grow = 0.25)
{
  Grid g;
  g.step_ns = 200000000;
  g.forecasts.resize(1);
  auto & f = g.forecasts.front();
  f.id = 7;
  f.vx = vx;
  f.vy = vy;
  f.standing = std::hypot(vx, vy) < 0.15;
  for (int i = 0; i < 49; ++i) {
    const double t = i*0.1, s = 0.05 + grow*t;
    f.mean_x.push_back(x+vx*t);
    f.mean_y.push_back(y+vy*t);
    f.cov_xx.push_back(s*s);
    f.cov_xy.push_back(0.);
    f.cov_yy.push_back(s*s);
  }
  return g;
}

// People walking at vx whose lateral position moves to y[k] in scenario k, with the matching mean and covariance.
Grid joint(double x, double vx, const std::vector<std::vector<double>> & people)
{
  Grid g = scene(x, 0., vx, 0.);
  g.forecasts.resize(people.size(), g.forecasts.front());
  for (size_t j = 0; j < people.size(); ++j) {
    auto & f = g.forecasts[j];
    f.id = 7+j;
    const double n = people[j].size();
    double mean = 0., spread = 0.;
    for (double y : people[j]) {mean += y/n;}
    for (double y : people[j]) {spread += (y-mean)*(y-mean)/n;}
    for (int i = 0; i < 49; ++i) {
      const double share = std::min(1., i*0.1);
      f.mean_y[i] = mean*share;
      f.cov_xx[i] = .01;
      f.cov_yy[i] = .01 + spread*share*share;
    }
    for (double y : people[j]) {
      for (int i = 0; i < 13; ++i) {
        f.scenario_x.push_back(x+vx*.4*i);
        f.scenario_y.push_back(y*std::min(1., i*.4));
      }
    }
  }
  return g;
}

Reference v3_trial(const Config & cfg)
{
  auto r = social_grid::v3::trial({{0., 0.}, {3., 0.}}, .48, .48, 0., cfg, 0.);
  r.active = true;
  return r;
}

int main()
{
  const std::vector<Point> path{{0., 0.}, {1.5, 0.}};
  auto free = [](const Reference &) {return true;};
  Config cfg;
  cfg.lateral = .25;
  auto decide = [&](const Grid & g, Memory & m, double stamp, auto clear, double start = 0.) {
      return plan(path, .4, read(g, .1), cfg, stamp, m, clear, start);
    };
  // The person ends up on one side, the robot takes the other, mirrored exactly.
  for (double sign : {1., -1.}) {
    Memory m;
    const auto d = decide(scene(2., 0., -.3, .4*sign), m, 1., free);
    CHECK(d.ref.active && d.ref.offset*sign < 0. && (d.left > .8) == (sign > 0.));
    Memory face;  // standing face to face, already half a step to the side
    CHECK(decide(scene(2., .25*sign, 0., 0., .15), face, 1., free).ref.offset*sign < 0.);
  }
  // Straight at the robot: keep right, do not wait in front of them.
  Memory m;
  auto d = decide(scene(2.5, 0., -.8, 0.), m, 1., free);
  CHECK(std::abs(d.left-.5) < 1.e-6 && d.ref.offset < 0. && d.ref.speed > 0. && std::string(d.ref.action()) == "RIGHT");
  // Undecided and still far away: only a small lean at reduced speed.
  Memory early;
  auto lean = decide(scene(4., 0., -.8, 0.), early, 1., free);
  CHECK(lean.ref.active && std::abs(std::abs(lean.ref.offset)-hint) < 1.e-9 && lean.ref.speed < .5*cfg.cruise);
  // They step to that same side while there is time: one noisy observation changes nothing,
  // lasting evidence changes the side once, and it then stays.
  d = decide(scene(2.2, 0., -.3, -.5), m, 1.1, free, -.05);
  CHECK(d.left < .25 && d.ref.offset < 0.);
  d = decide(scene(2.2, 0., -.3, -.5), m, 1.3, free, -.05);
  CHECK(d.ref.offset > 0.);
  d = decide(scene(2.1, -.1, -.3, 0.), m, 1.4, free, .02);
  CHECK(d.ref.offset > 0.);
  // The free side is a wall: use the other one, and yield when both are.
  Memory wall;
  CHECK(decide(scene(2.5, 0., -.8, 0.), wall, 1., [](const auto & r) {return r.offset >= 0.;}).ref.offset > 0.);
  Memory both;
  d = decide(scene(2.5, 0., -.8, 0.), both, 1., [](const auto & r) {return r.offset == 0.;});
  CHECK(d.ref.active && d.ref.offset == 0. && d.ref.speed <= .1*cfg.cruise);
  // Crossing: slow down and stay on the route. Leaving: carry on.
  Memory crossing, away;
  d = decide(scene(1.3, -1.6, 0., .55, .1), crossing, 1., free);
  CHECK(d.ref.active && d.ref.speed < cfg.cruise && d.ref.offset <= 0.);
  CHECK(!decide(scene(1.3, -1.2, 0., -.6), away, 1., free).ref.active);
  // The same distance counts less when the position is less certain, and never exceeds one.
  const social_grid::v4::Spread sure{.01, 0., .01}, vague{1., 0., 1.}, tilted{.5, .4, .5};
  CHECK(inside({0., 0.}, sure, .65) > .99 && inside({0., 0.}, vague, .65) < .3);
  CHECK(inside({1.2, 0.}, sure, .65) < .01 && inside({1.2, 0.}, vague, .65) > .1);
  CHECK(inside({.7, .7}, tilted, .65) > inside({.7, -.7}, tilted, .65));  // correlation channel
  // A malformed person is ignored.
  auto bad = scene(2., 0., 0., 0.);
  bad.forecasts[0].cov_xy.assign(49, 5.f);
  CHECK(read(bad, .1).empty() && read(scene(2., 0., 0., 0.), .7).empty());
  bad.forecasts[0].cov_xy.pop_back();
  CHECK(read(bad, .1).empty() && !available(Grid{}));
  // The rollout that steps to the free side is cheaper than the one that keeps straight.
  Memory c;
  const auto people = read(scene(2., 0., -.3, .4), .1);
  const auto chosen = plan(path, .4, people, cfg, 1., c, free).ref;
  const auto z = zones(chosen, people, cfg);
  const double straight = penalty(chosen, z, 1.75, [](double t) {return Point{.4*t, 0.};});
  const double aside = penalty(chosen, z, 1.75, [](double t) {return Point{.33*t, -.2*t};});
  // Near and far horizon. Somebody who will cross in about 2.5 s: planned for, once that has lasted, without a stop.
  Config two = cfg;
  two.near = 1.5;
  two.far_enter = .3;
  two.far_confirm = .3;
  two.far_speed = .5;
  CHECK(two.valid() && cfg.near_steps() == steps && two.near_steps() == 15);
  auto ahead = [&](const Grid & g, Memory & k, double stamp, const Config & with) {
      return plan(path, .4, read(g, .1), with, stamp, k, free);
    };
  const auto later = scene(1.2, -2., 0., .75, .05), soon = scene(.7, -.9, 0., .75, .05);
  Memory once, far, near;
  CHECK(ahead(later, once, 1., cfg).ref.active);  // one horizon reacts to the first message
  CHECK(!ahead(later, far, 1., two).ref.active && !ahead(later, far, 1.2, two).ref.active);
  d = ahead(later, far, 1.35, two);
  CHECK(d.ref.active && !d.immediate && d.ref.speed >= .5*two.cruise - 1.e-9);
  d = ahead(soon, near, 1., two);  // close: at once, and as slow as it takes
  CHECK(d.ref.active && d.immediate && d.ref.speed < .5*two.cruise);
  // A gap in the evidence starts the wait again, and so does another person.
  Memory gap;
  CHECK(!ahead(later, gap, 1., two).ref.active && !ahead(scene(3., 3., 0., .5), gap, 1.2, two).ref.active);
  CHECK(!ahead(later, gap, 1.4, two).ref.active && ahead(later, gap, 1.75, two).ref.active);
  Config bad_horizon = two;
  bad_horizon.near = .2;
  CHECK(!bad_horizon.valid());
  // Joint scenarios. Somebody turns off to one side or the other: the middle is free in every scenario, though
  // their mean walks right through it.
  Curve straight_on, left_side;
  for (int i = 0; i <= steps; ++i) {straight_on[i] = {.48*dt*i, 0.}; left_side[i] = {.48*dt*i, 1.3*std::min(1., dt*i)};}
  const auto fork = joint(3., -1., {{1.4, -1.4, 1.4, -1.4}});
  CHECK(worst(straight_on, read(fork, .1), cfg).probability < .02);
  CHECK(worst(straight_on, read(fork, .1, false), cfg).probability > .2);
  CHECK(worst(left_side, read(fork, .1), cfg).probability > .45 && worst(left_side, read(fork, .1), cfg).probability < .55);
  // Two people who each block the left half of the time: always one of them, or both together.
  const auto turns = joint(3., -1., {{1.4, -1.4, 1.4, -1.4}, {-1.4, 1.4, -1.4, 1.4}});
  const auto group = joint(3., -1., {{1.4, -1.4, 1.4, -1.4}, {1.4, -1.4, 1.4, -1.4}});
  CHECK(worst(left_side, read(turns, .1), cfg).probability > .95);
  CHECK(worst(left_side, read(group, .1), cfg).probability < .55);
  // The same in the cost of a rollout.
  auto cost = [&](const Grid & g, const Curve & c) {
      Reference r = v3_trial(cfg);
      return penalty(r, zones(r, read(g, .1), cfg), 3.5, [&](double t) {return c[std::lround(t/dt)];}) -
             penalty(r, {}, 3.5, [&](double t) {return c[std::lround(t/dt)];});
    };
  CHECK(cost(fork, straight_on) < .5*cost(fork, left_side) && cost(turns, left_side) > 1.5*cost(group, left_side));
  // The route stays as it is where V4 would react to the mean, and is left for a scenario that meets the robot.
  Memory open, blocked;
  CHECK(!decide(fork, open, 1., free).ref.active);
  CHECK(decide(joint(3., -1., {{0., .1, -.1, 1.4}}), blocked, 1., free).ref.active);
  // Scenarios that are known less exactly count for more people nearby, and a higher threshold waits for more of them.
  Config rough = cfg, late = cfg;
  rough.error = .3;
  late.enter = late.far_enter = .4;
  CHECK(rough.valid() && late.valid());
  CHECK(worst(straight_on, read(fork, .1, true, rough), rough).probability > worst(straight_on, read(fork, .1), cfg).probability + .02);
  const auto third = joint(3., -1., {{0., 1.4, -1.4}});
  Memory one, two_;
  CHECK(plan(path, .4, read(third, .1), cfg, 1., one, free).ref.active && !plan(path, .4, read(third, .1), late, 1., two_, free).ref.active);
  late.accept = .5;
  CHECK(!late.valid());  // a manoeuvre must be better than what started it
  // Different numbers of scenarios cannot belong together: back to mean and covariance.
  auto uneven = turns;
  uneven.forecasts[1].scenario_x.resize(13);
  uneven.forecasts[1].scenario_y.resize(13);
  CHECK(scenarios(turns) == 4 && scenarios(uneven) == 0 && read(uneven, .1)[0].futures.empty());
  auto broken = turns;
  broken.forecasts[0].scenario_x[5] = NAN;
  CHECK(read(broken, .1).size() == 2 && read(broken, .1)[0].futures.empty() && !read(broken, .1)[1].futures.empty());
  std::cout << "penalty straight " << straight << " aside " << aside << "\n";
  CHECK(aside + .3 < straight);
  return 0;
}
