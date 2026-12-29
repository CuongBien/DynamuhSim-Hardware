#pragma once

#include <map>
#include <numeric>
#include <utility>
#include "social_v4.hpp"

// Judges the joint scenarios of social_profile:=jmid_risk by how bad a meeting would be, not only by how often one happens.
// Near and far forecast are used differently: soon there is no time left to correct a mistake, so the worst scenarios
// decide. What is still far away is averaged and fades, because the next forecast can correct it.
namespace social_grid::risk
{
using v3::Config;
using v3::Curve;
using v3::Point;
using v3::Reference;
using v3::dt;
using v3::steps;
using v4::Person;

// Mean of the worst share `tail` of the values (conditional value at risk). tail = 1 is the plain mean.
template<class T>
T tail_mean(std::vector<T> values, double tail)
{
  if (values.empty()) {return 0;}
  const double wanted = std::max(1., tail*values.size());
  const size_t whole = std::min(values.size(), static_cast<size_t>(wanted));
  std::partial_sort(values.begin(), values.begin() + std::min(values.size(), whole + 1), values.end(), std::greater<T>());
  T sum = 0;
  for (size_t i = 0; i < whole; ++i) {sum += values[i];}
  if (whole < values.size()) {sum += static_cast<T>(wanted-whole)*values[whole];}
  return sum/static_cast<T>(wanted);
}

struct Pair {size_t a = 0, b = 0;};

// People who are together now and still are in most scenarios at the far end: do not walk between them.
inline std::vector<Pair> groups(const std::vector<Person> & people, const Config & cfg)
{
  std::vector<Pair> result;
  if (cfg.together <= 0.) {return result;}
  for (size_t a = 0; a < people.size(); ++a) {
    for (size_t b = a + 1; b < people.size(); ++b) {
      const auto & p = people[a], & q = people[b];
      if (p.futures.empty() || p.futures.size() != q.futures.size() ||
        (p.xy[0]-q.xy[0]).squared() > cfg.together*cfg.together || (p.v-q.v).squared() > 0.25) {continue;}
      size_t still = 0;
      for (size_t s = 0; s < p.futures.size(); ++s) {
        const double reach = 1.3*cfg.together;
        still += (p.futures[s][24]-q.futures[s][24]).squared() < reach*reach;
      }
      if (still >= 0.7*p.futures.size()) {result.push_back({a, b});}
    }
  }
  return result;
}

// Everybody who can matter within the time looked ahead, as single numbers next to each other: the loops over scenarios
// below then run four at a time.
constexpr size_t most = 32;
using Row = std::array<float, most>;

struct Body
{
  uint64_t id = 0;
  bool standing = false;
  std::array<float, steps + 1> soft{};
  std::vector<float> x, y;  // [time * count + scenario]
  std::array<float, steps + 1> cx{}, cy{}, spread{};  // circle around the scenarios at each time
  Curve mean{};
};

struct Scene
{
  size_t count = 0;
  std::vector<Body> bodies;
  std::vector<std::array<size_t, 2>> pairs;  // of bodies, see groups()
  Config cfg;
  std::array<float, steps + 1> fade{};
};

inline Scene scene_of(const std::vector<Person> & people, const Config & cfg, Point robot)
{
  Scene scene;
  scene.cfg = cfg;
  for (const auto & p : people) {scene.count = std::max(scene.count, std::min(p.futures.size(), most));}
  for (int i = 0; i <= steps; ++i) {scene.fade[i] = std::exp(-cfg.fade*std::max(0, i-cfg.near_steps())*dt);}
  const double range = cfg.cruise*steps*dt + cfg.radius + 0.6;  // out of reach for every plan
  std::vector<size_t> index(people.size(), most*most);
  for (size_t j = 0; j < people.size(); ++j) {
    const auto & p = people[j];
    if (!scene.count || p.futures.size() < scene.count) {continue;}
    Body body;
    body.id = p.id;
    body.standing = p.standing;
    bool close = false;
    body.x.reserve((steps+1)*scene.count);
    body.y.reserve((steps+1)*scene.count);
    for (int i = 0; i <= steps; ++i) {
      body.soft[i] = p.softness(i);
      for (size_t s = 0; s < scene.count; ++s) {
        body.x.push_back(p.futures[s][i].x);
        body.y.push_back(p.futures[s][i].y);
        close = close || (p.futures[s][i]-robot).squared() < range*range;
      }
    }
    if (close) {
      for (int i = 0; i <= steps; ++i) {
        const float * x = body.x.data() + i*scene.count, * y = body.y.data() + i*scene.count;
        const auto [x0, x1] = std::minmax_element(x, x + scene.count);
        const auto [y0, y1] = std::minmax_element(y, y + scene.count);
        body.cx[i] = 0.5f*(*x0+*x1);
        body.cy[i] = 0.5f*(*y0+*y1);
        body.spread[i] = 0.5f*std::hypot(*x1-*x0, *y1-*y0);
        body.mean[i] = Point{std::accumulate(x, x + scene.count, 0.f), std::accumulate(y, y + scene.count, 0.f)}*(1./scene.count);
      }
      index[j] = scene.bodies.size();
      scene.bodies.push_back(std::move(body));
    }
  }
  for (const auto & pair : groups(people, cfg)) {
    if (index[pair.a] < most*most && index[pair.b] < most*most) {scene.pairs.push_back({index[pair.a], index[pair.b]});}
  }
  return scene;
}

// Normal distribution function within 0.03, without a library call.
inline float ramp(float z)
{
  const float c = std::min(1.f, std::max(-1.f, 0.5f*z));
  return 0.5f + c*(0.75f - 0.25f*c*c);
}

struct Risk
{
  double near = 0., far = 0., chance = 0., ttc = -1.;  // chance: share of scenarios with anybody in the personal zone
  uint64_t id = 0;  // who causes most of it
  std::vector<double> later;  // far harm of each scenario
  std::array<float, steps + 1> at{};  // mean over the scenarios at each even step, the worst person
  double total() const {return near + far - near*far;}
};

// Harm of one robot motion over all scenarios and people, 0 to 1. A contact is worse the faster the two meet, and worse
// when the robot itself is moving: a robot that already stands is the least it can do.
inline Risk assess(
  const Curve & robot, const Scene & scene, bool squeeze = false, int until = steps, int from = 0, double tail = 0.)
{
  Risk result;
  const size_t n = scene.count;
  if (!n || scene.bodies.empty()) {return result;}
  const auto & cfg = scene.cfg;
  Row near{}, far{}, met{};
  Row entry;
  entry.fill(steps + 1);
  const int soon = cfg.near_steps();
  const float comfort = cfg.comfort, calm = cfg.calm, per_speed = 1./(cfg.fast*cfg.fast*dt*dt), contact = cfg.body;
  double worst = 0.;
  for (const auto & p : scene.bodies) {
    const float radius = squeeze && p.standing ? cfg.passing : cfg.radius, body = std::min<float>(contact, radius);
    Row soonest{}, latest{}, first{}, second{};
    // Every 0.2 s: at walking speed that misses the closest approach by 2 cm at most.
    for (int i = from; i <= until; i += 2) {
      const int j = i > from ? i - 1 : i + 1;  // the other end of the step that gives the speed
      const float * x = p.x.data() + i*n, * y = p.y.data() + i*n;
      const float * u = p.x.data() + std::min(j, steps)*n, * v = p.y.data() + std::min(j, steps)*n;
      const float px = robot[i].x, py = robot[i].y, qx = robot[std::min(j, steps)].x, qy = robot[std::min(j, steps)].y;
      const float own = std::min<double>(1., std::sqrt((robot[i]-robot[std::min(j, steps)]).squared())/(0.2*dt));
      const float weight = (1.f-comfort)*float(cfg.still + (1.-cfg.still)*own), per_soft = 1.f/p.soft[i];
      const float reach = radius + 2.f*p.soft[i] + p.spread[i], step = i, ox = p.cx[i]-px, oy = p.cy[i]-py;
      if (ox*ox + oy*oy > reach*reach) {continue;}  // out of reach of every scenario
      Row harm, zone;
      for (size_t s = 0; s < n; ++s) {
        const float dx = x[s]-px, dy = y[s]-py, wx = dx-(u[s]-qx), wy = dy-(v[s]-qy);
        const float distance = std::sqrt(dx*dx + dy*dy), part = std::min(1.f, (wx*wx + wy*wy)*per_speed);
        zone[s] = ramp((radius-distance)*per_soft);
        harm[s] = comfort*zone[s] + weight*(calm + (1.f-calm)*part)*ramp((body-distance)*per_soft);
      }
      auto & window = i <= soon ? soonest : latest;
      const float fade = scene.fade[i];
      float sum = 0.f;
      for (size_t s = 0; s < n; ++s) {sum += harm[s];}
      result.at[i] = std::max(result.at[i], sum/n);
      for (size_t s = 0; s < n; ++s) {
        window[s] = std::max(window[s], harm[s]*fade);
        met[s] = std::max(met[s], zone[s]);
        entry[s] = zone[s] >= 0.5f ? std::min(entry[s], step) : entry[s];
      }
      if (i == 0) {first = harm;}
      if (i == 2) {second = harm;}
    }
    double mine = 0.;
    for (size_t s = 0; s < n; ++s) {
      const float peak = std::max(soonest[s], latest[s]);
      if (!from && first[s] > 0.f && second[s] <= first[s] && peak <= first[s] + 1.e-6f) {continue;}  // moving apart
      near[s] = std::max(near[s], soonest[s]);
      far[s] = std::max(far[s], latest[s]);
      mine += peak;
    }
    if (mine > worst || !result.id) {worst = mine; result.id = p.id;}
  }
  for (const auto & pair : scene.pairs) {  // through the middle of a group: unpleasant, never a contact
    const auto & p = scene.bodies[pair[0]], & q = scene.bodies[pair[1]];
    float early = 0.f, late = 0.f;
    for (int i = from; i <= until; i += 2) {
      // They stay together in most scenarios, so their mean positions tell enough.
      const double d2 = v3::segment_squared(p.mean[i]-robot[i], q.mean[i]-robot[i]), reach = contact + 2.*p.soft[i];
      if (d2 > reach*reach) {continue;}
      auto & value = i <= soon ? early : late;
      value = std::max(value, comfort*ramp((contact-float(std::sqrt(d2)))/p.soft[i])*scene.fade[i]);
    }
    for (size_t s = 0; s < n; ++s) {
      near[s] = std::max(near[s], early);
      far[s] = std::max(far[s], late);
    }
  }
  for (size_t s = 0; s < n; ++s) {result.chance += (met[s] >= 0.5f)/double(n);}
  std::vector<int> entries(entry.begin(), entry.begin() + n);
  result.ttc = v4::time_of(entries, 0.3);
  result.later.assign(far.begin(), far.begin() + n);
  result.near = tail_mean(std::vector<double>(near.begin(), near.begin() + n), tail > 0. ? tail : cfg.near_tail);
  result.far = tail_mean(result.later, cfg.far_tail);
  return result;
}

// The first near seconds of a plan, then another speed and offset: what the robot can still change once it sees more.
inline Reference change_of_plan(
  const Reference & first, const std::vector<Point> & path, double speed, double target, double side, const Config & cfg, double start)
{
  const int soon = cfg.near_steps();
  const double rate = std::max(cfg.lateral, 0.15);
  Reference ref = first;
  double way = 0., offset = start, passed = 0.;
  size_t j = 1;
  auto length_of = [&](size_t k) {return std::sqrt((path[k]-path[k-1]).squared());};
  for (int i = 1; i <= steps; ++i) {
    const double goal = i <= soon ? first.speed : target, wanted = i <= soon ? first.offset : side;
    const double next = speed + std::clamp(goal-speed, -cfg.decel*dt, cfg.decel*dt);
    way += (speed+next)*dt/2;
    speed = next;
    offset += std::clamp(wanted-offset, -rate*dt, rate*dt);
    if (i <= soon) {continue;}
    // Along the route, straight on beyond its end.
    for (; j + 1 < path.size() && passed + length_of(j) < way; ++j) {passed += length_of(j);}
    const double length = length_of(j);
    const Point forward = length > 1.e-6 ? (path[j]-path[j-1])*(1./length) : first.direction[i];
    const Point pos = path[j-1] + forward*(way-passed);
    ref.direction[i] = forward;
    ref.xy[i] = pos + forward.left()*offset;
  }
  return ref;
}

// Far harm when the robot may still change its mind: each scenario is met with the way that suits it best. The robot
// will not know for sure which scenario comes true, so only the share cfg.recourse of the difference counts.
template<class Clear>
double with_recourse(
  const Reference & plan, const Risk & risk, const std::vector<Point> & path, double speed, const Scene & scene,
  const Config & cfg, bool squeeze, double start, Clear clear)
{
  if (cfg.recourse <= 0. || risk.far < 0.01 || risk.later.empty()) {return risk.far;}
  std::vector<double> least = risk.later;
  for (double side : {0., -.4, .4}) {
    if (side != 0. && cfg.lateral <= 0.) {continue;}
    for (double part : {1., .4, 0.}) {
      const double target = part*cfg.cruise;
      if (side == 0. && std::abs(target-plan.speed) < 0.01) {continue;}
      const auto other = change_of_plan(plan, path, speed, target, plan.offset + side, cfg, start);
      if (side != 0. && !clear(other)) {continue;}
      const auto later = assess(other.xy, scene, squeeze, steps, cfg.near_steps()).later;
      const double effort = 0.04*(side != 0.) + 0.04*(1.-part);
      for (size_t s = 0; s < least.size() && s < later.size(); ++s) {least[s] = std::min(least[s], later[s] + effort);}
    }
  }
  for (size_t s = 0; s < least.size(); ++s) {least[s] = (1.-cfg.recourse)*risk.later[s] + cfg.recourse*least[s];}
  return tail_mean(least, cfg.far_tail);
}

// Like v4::plan, but the way past is the one with the least harm for everybody together, out of a finer set, including
// full speed and a short step back. It still starts only when keeping on is risky enough: without that threshold the
// robot dodged people who were never in its way.
template<class Clear>
v4::Plan plan(
  const std::vector<Point> & path, double speed, const std::vector<Person> & people,
  const Config & cfg, double stamp, v4::Memory & memory, Clear clear, double start = 0.)
{
  v4::Plan result;
  if (path.size() < 2 || people.empty() || !std::isfinite(speed)) {
    memory = {};
    return result;
  }
  speed = std::clamp(speed, -cfg.back, cfg.cruise);
  result.ref = v3::trial(path, speed, cfg.cruise, 0., cfg, start);
  const auto & keep = result.ref;
  const auto scene = scene_of(people, cfg, keep.xy[0]);
  // The real robot moves aside more slowly than its limit: plans are judged with the speed it reaches, and MPPI is asked
  // for the limit.
  auto real = cfg;
  real.lateral *= cfg.agility;
  Risk now = assess(v3::trial(path, speed, cfg.cruise, 0., real, start).xy, scene);
  now.far = with_recourse(keep, now, path, speed, scene, real, false, start, clear);
  const bool recent = memory.last_conflict >= 0. && stamp >= memory.last_conflict && stamp-memory.last_conflict < 0.6;
  result.nominal = v4::worst(keep.xy, people, cfg);
  result.risk = now.total();
  result.grouped = !scene.pairs.empty();
  if (now.id) {result.nominal.id = now.id;}
  const double ease = recent ? v4::leave : 1.;
  result.immediate = now.near >= ease*cfg.near_harm;
  if (!result.immediate) {
    if (now.far < ease*cfg.far_harm) {
      if (!recent) {memory = {};}
      return result;
    }
    if (!recent) {  // the far forecast must hold for a moment before it changes the plan
      const double since = memory.since >= 0. && stamp >= memory.since && stamp-memory.last_seen < 0.35 ? memory.since : stamp;
      if (stamp-since < cfg.far_confirm - 1.e-6) {
        memory = {};
        memory.since = since;
        memory.last_seen = stamp;
        return result;
      }
    }
  }
  const auto & person = *std::find_if(people.begin(), people.end(),
      [&](const auto & p) {return p.id == result.nominal.id;});
  const int m = result.nominal.closest;
  result.left = v4::left_of(person, m, keep.xy[m], keep.direction[m].left());
  const double floor = result.immediate ? 0. : cfg.far_speed;
  const double last = recent ? memory.offset : start;
  // Nothing safe and better than standing: brake where it is.
  Reference choice = v3::trial(path, speed, cfg.cruise*floor, start, cfg, start);
  // Cheapest first. Harm only adds to the price, so the search ends as soon as the effort alone costs more than the best.
  struct Option {double effort, offset, part; bool squeeze;};
  std::vector<Option> options;
  for (double offset : {0., -.12, .12, -.25, .25, -.4, .4, -.55, .55, -.7, .7, -.85, .85}) {
    // What cannot be reached in the time looked ahead is not an offer.
    if ((offset != 0. && cfg.lateral <= 0.) || std::abs(offset-start) > cfg.lateral*steps*dt + 1.e-6) {continue;}
    for (double part : {1., .65, .35, .12, 0., -1.}) {
      if (part >= 0. ? part < floor : (!result.immediate || cfg.back <= 0.)) {continue;}
      const double effort = cfg.aside*std::abs(offset) + cfg.slow*(1.-std::min(1., part)) + cfg.change*std::abs(offset-last) +
        (recent && memory.side*offset < 0. ? cfg.change : 0.) + (offset > 0. ? 0.02 : 0.);  // undecided: keep right
      options.push_back({effort, offset, part, false});
      if (person.standing) {options.push_back({effort + 0.1, offset, part, true});}
    }
  }
  std::sort(options.begin(), options.end(), [](const auto & a, const auto & b) {return a.effort < b.effort;});
  std::map<std::pair<double, bool>, double> reach;  // harm of passing a standing person, by offset
  double best = std::numeric_limits<double>::infinity();
  int tried = 0;
  for (const auto & o : options) {
    if (o.effort >= best) {break;}  // the rest cannot be better
    const double target = o.part >= 0. ? cfg.cruise*o.part : -cfg.back;
    Risk r = assess(v3::trial(path, speed, target, o.offset, real, start).xy, scene, o.squeeze);
    if (person.standing) {  // too slow to ever reach a standing person is not a way past them
      const auto [it, fresh] = reach.try_emplace({o.offset, o.squeeze}, 0.);
      if (fresh) {it->second = 0.5*assess(v3::trial(path, cfg.cruise, cfg.cruise, o.offset, cfg, o.offset).xy, scene, o.squeeze).total();}
      if (it->second > r.far) {r.far = it->second; r.later.clear();}
    }
    auto least = r;
    if (!r.later.empty()) {least.far *= 1.-cfg.recourse;}
    if (o.effort + cfg.hit*least.total() >= best) {continue;}
    auto ref = v3::trial(path, speed, target, o.offset, cfg, start);
    ref.passing = o.offset != 0. || o.part < 0.;
    ref.squeeze = o.squeeze;
    // A stop on the spot needs no free space. Everything else does, stepping back too.
    if ((ref.speed != 0. || std::abs(o.offset-start) > 0.02) && !clear(ref)) {continue;}
    if (++tried <= 12) {r.far = with_recourse(ref, r, path, speed, scene, real, o.squeeze, start, clear);}
    const double cost = o.effort + cfg.hit*r.total();
    if (cost >= best) {continue;}
    best = cost;
    choice = ref;
    result.after = r.total();
  }
  const bool moved = choice.offset != 0.;
  memory.id = result.nominal.id;
  memory.last_conflict = stamp;
  memory.offset = choice.offset;
  if (moved) {
    memory.side = choice.offset > 0. ? 1. : -1.;
    memory.last_side = stamp;
  } else if (stamp-memory.last_side > 1.) {memory.side = 0.;}
  choice.active = moved || choice.speed < cfg.cruise - 1.e-6;
  if (choice.speed < 0.) {choice.name = "BACK";}
  result.ref = choice;
  return result;
}

// Tracking of the reference as in v4::penalty. Being near people costs the harm of whole scenarios: the exponent also
// carries the speed at which the two would meet and how far away the moment is, and the worst scenarios weigh more.
struct Crowd
{
  size_t count = 0;
  struct One
  {
    std::array<float, steps + 1> wide{}, high{};
    std::array<float, steps + 1> cx{}, cy{}, reach2{};  // outside this circle every scenario costs less than 1e-4
    std::vector<float> x, y, dx, dy;  // [time][scenario], position and the step of the last 0.2 s
  };
  std::vector<One> people;
};

inline Crowd crowd(const Reference & ref, const std::vector<Person> & people, const Config & cfg)
{
  Crowd c;
  for (const auto & p : people) {c.count = std::max(c.count, p.futures.size());}
  c.count = std::min<size_t>(c.count, 32);
  for (const auto & p : people) {
    if (p.futures.size() < c.count || !c.count) {continue;}
    // Nobody who stays far away from every rollout: the robot covers at most 1.7 m in the time looked ahead.
    double least = std::numeric_limits<double>::infinity();
    for (const auto & f : p.futures) {
      for (int i = 0; i <= steps; i += 2) {least = std::min(least, (f[i]-ref.xy[i]).squared());}
    }
    if (least > 2.5*2.5) {continue;}
    Crowd::One one;
    const double width = v4::radius_for(p, cfg, ref.squeeze)/1.6, base = width*width;
    for (int i = 0; i <= steps; ++i) {
      const double soft = base + p.softness(i)*p.softness(i);
      one.wide[i] = 0.5/soft;
      one.high[i] = std::log(base/soft) - cfg.fade*std::max(0., i*dt-cfg.near);
      Point low = p.futures[0][i], high = low;
      for (size_t s = 1; s < c.count; ++s) {
        const Point q = p.futures[s][i];
        low = {std::min(low.x, q.x), std::min(low.y, q.y)};
        high = {std::max(high.x, q.x), std::max(high.y, q.y)};
      }
      one.cx[i] = 0.5*(low.x+high.x);
      one.cy[i] = 0.5*(low.y+high.y);
      const double reach = 0.5*std::sqrt((high-low).squared()) + std::sqrt(std::max(0.f, 9.f+one.high[i])/one.wide[i]);
      one.reach2[i] = reach*reach;
      for (size_t s = 0; s < c.count; ++s) {one.x.push_back(p.futures[s][i].x); one.y.push_back(p.futures[s][i].y);}
      for (size_t s = 0; s < c.count; ++s) {
        const Point step = p.futures[s][i]-p.futures[s][std::max(0, i-2)];
        one.dx.push_back(step.x);
        one.dy.push_back(step.y);
      }
    }
    c.people.push_back(one);
  }
  return c;
}

template<class Sample>
double penalty(const Reference & ref, const Crowd & crowd, const Config & cfg, double duration, Sample sample, double proximity)
{
  if (!ref.active || !(duration > 0.)) {return 0.;}
  double excess = 0., lateral = 0.;
  std::array<float, 32> highest;
  highest.fill(-30.f);
  const float gain = -std::log(cfg.calm), per_speed = 1.f/(cfg.fast*cfg.fast*0.04f);  // 0.2 s between two samples
  int count = 0;
  Point error;
  std::array<float, steps + 1> rx, ry;
  rx[0] = ref.xy[0].x;
  ry[0] = ref.xy[0].y;
  for (int i = 1; i <= steps; ++i) {
    if (i*dt <= duration + 1.e-6) {
      error = sample(i*dt) - ref.xy[i];
      const double ahead = error.dot(ref.direction[i]);
      excess += ref.passing ? std::abs(ahead) : std::max(0., ahead);
      if (ref.offset != 0. || ref.escape) {lateral += std::abs(error.dot(ref.direction[i].left()));}
      ++count;
    }
    rx[i] = ref.xy[i].x + error.x;
    ry[i] = ref.xy[i].y + error.y;
  }
  const size_t n = crowd.count;
  const int sampled = count + count % 2;  // beyond it a rollout only follows the plan: every other look is enough
  for (const auto & p : crowd.people) {
    for (int i = 2; i <= steps; i += i < sampled ? 2 : 4) {
      const float px = rx[i], py = ry[i], ox = p.cx[i]-px, oy = p.cy[i]-py;
      if (ox*ox + oy*oy > p.reach2[i]) {continue;}
      const float sx = px-rx[i-2], sy = py-ry[i-2], wide = p.wide[i], top = p.high[i] - gain;
      const float * x = p.x.data() + i*n, * y = p.y.data() + i*n, * u = p.dx.data() + i*n, * v = p.dy.data() + i*n;
      for (size_t s = 0; s < n; ++s) {
        const float dx = x[s]-px, dy = y[s]-py, wx = u[s]-sx, wy = v[s]-sy;
        highest[s] = std::max(highest[s], top - wide*(dx*dx + dy*dy) + gain*std::min(1.f, (wx*wx + wy*wy)*per_speed));
      }
    }
  }
  double peak = 0.;
  if (!crowd.people.empty()) {
    std::sort(highest.begin(), highest.begin() + crowd.count, std::greater<float>());
    const size_t worst = std::max<size_t>(1, std::lround(cfg.near_tail*crowd.count));
    double sum = 0., high = 0.;
    for (size_t s = 0; s < crowd.count; ++s) {
      const double value = std::exp(highest[s]);
      sum += value;
      if (s < worst) {high += value;}
    }
    peak = (1.-cfg.averse)*sum/crowd.count + cfg.averse*high/worst;
  }
  return (6.*excess + cfg.follow*lateral)/std::max(1, count) + proximity*peak;
}
}  // namespace social_grid::risk
