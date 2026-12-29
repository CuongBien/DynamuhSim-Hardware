// ROS graph test only. Runs Jazzy MPPI in memory, without a command publisher.
// optimizer_probe sample.cdr fixed|moving    synthetic people of check_optimizer.py, in real time
// optimizer_probe --scenes                   scenes from stdin in simulated time, see drive_scenes() there
// optimizer_probe --live                     one control step per request, for the world of tools/ablation/world.py
#include <fstream>
#include <iomanip>
#include <iostream>
#include <thread>
#include <xtensor/xrandom.hpp>
#include "rcl/time.h"
#include "nav2_mppi_controller/optimizer.hpp"
#include "mecanum_social_grid/msg/timed_grid.hpp"
#include "mecanum_social_grid/msg/social_decision.hpp"

using Grid = mecanum_social_grid::msg::TimedGrid;
using Decision = mecanum_social_grid::msg::SocialDecision;

// Empty local costmap from 1.5 m behind the robot, width x height metres.
std::shared_ptr<nav2_costmap_2d::Costmap2DROS> local_map(int width, int height)
{
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("v3_local");
  map->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
  map->set_parameters({
    rclcpp::Parameter("footprint", "[[0.1275, 0.110], [0.1275, -0.110], [-0.1275, -0.110], [-0.1275, 0.110]]"),
    rclcpp::Parameter("footprint_padding", 0.02),
    rclcpp::Parameter("global_frame", "odom"), rclcpp::Parameter("origin_x", -1.5),
    rclcpp::Parameter("origin_y", -height / 2.), rclcpp::Parameter("width", width),
    rclcpp::Parameter("height", height), rclcpp::Parameter("resolution", 0.03),
    rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"})});
  return map;
}

constexpr int64_t step_ns = 50000000, warmup = 24;

// One closed loop. scene holds the serialized grid that arrives at each control step, empty for none.
int run_scene(
  const std::string & name, unsigned seed, int64_t start, const std::vector<rclcpp::SerializedMessage> & scene)
{
  xt::random::seed(seed);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("v3_probe");
  auto clock = node->get_clock()->get_clock_handle();
  int64_t now = start - warmup * step_ns;
  const auto set_time = [&] {return rcl_set_ros_time_override(clock, now) == RCL_RET_OK;};
  if (rcl_enable_ros_time_override(clock) != RCL_RET_OK || !set_time()) {return 10;}
  node->declare_parameter("controller_frequency", 20.);
  auto map = local_map(9, 6);
  if (map->configure().label() != "inactive") {return 5;}
  mppi::ParametersHandler handler(node);
  mppi::Optimizer optimizer;
  optimizer.initialize(node, "FollowPath", map, &handler);
  const std::string topic = node->get_parameter("FollowPath.SocialGridCritic.topic").as_string();
  auto pub = rclcpp::create_publisher<Grid>(node, topic, rclcpp::QoS(1).best_effort());
  Decision last;
  auto sub = node->create_subscription<Decision>("/social/decision", 1,
    [&](Decision::ConstSharedPtr d) {last = *d;});
  // Created after the subscription of the critic, on the same node. The decision confirms which grid was used.
  int64_t received = 0;
  auto echo = node->create_subscription<Grid>(topic, rclcpp::QoS(1).best_effort(),
    [&](Grid::ConstSharedPtr g) {received = rclcpp::Time(g->header.stamp).nanoseconds();});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  const auto wait_for = [&](auto done) {
      const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (!done() && std::chrono::steady_clock::now() < until) {
        exec.spin_some();
        if (!done()) {std::this_thread::sleep_for(std::chrono::microseconds(200));}
      }
      return done();
    };
  if (!wait_for([&] {return pub->get_subscription_count() == 2 && sub->get_publisher_count() == 1;})) {return 4;}

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.orientation.w = 1.;
  auto goal = pose.pose;
  goal.position.x = 12.;
  nav_msgs::msg::Path plan;
  plan.header = pose.header;
  plan.poses.assign(47, pose);
  geometry_msgs::msg::Twist speed;
  speed.linear.x = .4;
  Grid blank;
  blank.header.frame_id = "odom";
  blank.step_ns = 100000000;
  blank.origin_x = -1.5;
  blank.origin_y = -3.;
  blank.resolution = .05;
  blank.width = blank.height = 120;
  blank.cost_scale = 1.;
  blank.data.assign(13 * 120 * 120, 0);
  double yaw = 0.;
  std::cout << "SCENE " << name << '\n';
  for (int i = -warmup; i < static_cast<int>(scene.size()); ++i, now += step_ns) {
    if (!set_time()) {return 10;}
    int64_t expected = 0;
    if (i < 0) {
      expected = now - 100000000;
      blank.header.stamp = rclcpp::Time(expected);
      pub->publish(blank);
    } else if (scene[i].size()) {
      Grid g;
      rclcpp::Serialization<Grid>().deserialize_message(&scene[i], &g);
      expected = rclcpp::Time(g.header.stamp).nanoseconds();
      pub->publish(scene[i]);
    }
    if (expected && !wait_for([&] {return received == expected;})) {return 6;}
    exec.spin_some();
    for (size_t j = 0; j < plan.poses.size(); ++j) {
      plan.poses[j].pose.position.x = pose.pose.position.x + .03 * j;
    }
    speed = optimizer.evalControl(pose, speed, plan, goal, nullptr).twist;
    // The decision of this very step, made with the grid that was just sent.
    if (!wait_for([&] {return rclcpp::Time(last.header.stamp).nanoseconds() == now;})) {return 7;}
    if (expected && rclcpp::Time(last.observation_stamp).nanoseconds() != expected) {return 8;}
    if (i < 0) {continue;}
    auto & p = pose.pose.position;
    std::cout << p.x << ' ' << p.y << ' ' << yaw << ' ' << speed.linear.x << ' ' << speed.linear.y << ' '
              << speed.angular.z << ' ' << last.action << ' ' << last.track_id << ' ' << last.hypothesis << ' '
              << last.ttc_s << ' ' << last.conflict_probability << '\n';
    p.x += .05 * (speed.linear.x * std::cos(yaw) - speed.linear.y * std::sin(yaw));
    p.y += .05 * (speed.linear.x * std::sin(yaw) + speed.linear.y * std::cos(yaw));
    yaw += speed.angular.z * .05;
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
  }
  std::cout << "END" << std::endl;
  map->cleanup();
  return 0;
}

int run_scenes()
{
  std::cout << std::setprecision(9);
  std::string word, name;
  while (std::cin >> word >> name) {
    unsigned seed;
    int64_t start;
    size_t steps, bytes;
    std::cin >> seed >> start >> steps;
    std::vector<rclcpp::SerializedMessage> scene(steps);
    for (auto & message : scene) {
      std::cin >> bytes;
      std::cin.get();
      if (!bytes) {continue;}
      message.reserve(bytes);
      auto & raw = message.get_rcl_serialized_message();
      std::cin.read(reinterpret_cast<char *>(raw.buffer), bytes);
      raw.buffer_length = bytes;
    }
    const int result = std::cin ? run_scene(name, seed, start, scene) : 3;
    if (result) {
      std::cerr << "Scene " << name << " failed, code " << result << std::endl;
      return result;
    }
  }
  return 0;
}

// The world is simulated by the caller, which sends pose, route, local costmap and people for every control step and
// gets the command of the real controller back. Answers "FAIL" when MPPI finds no valid command, as Nav2 would see it.
struct Request
{
  int64_t now;                 // ns, steps of 50 ms. 0 starts over with a fresh controller
  double x, y, yaw, vx, vy, wz, goal_x, goal_y, origin_x, origin_y;
  int32_t path, map, grid, seed;  // number of route points, bytes of the costmap (0: unchanged) and of the grid
};

int run_live()
{
  std::cout << std::setprecision(6);
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map;
  std::unique_ptr<mppi::ParametersHandler> handler;
  std::unique_ptr<mppi::Optimizer> optimizer;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec;
  rclcpp::Publisher<Grid>::SharedPtr pub;
  rclcpp::Subscription<Decision>::SharedPtr sub;
  Decision last;
  Request r;
  while (std::cin.read(reinterpret_cast<char *>(&r), sizeof(r))) {
    std::vector<double> route(2*r.path);
    std::cin.read(reinterpret_cast<char *>(route.data()), route.size()*sizeof(double));
    std::vector<char> cells(r.map);
    std::cin.read(cells.data(), cells.size());
    rclcpp::SerializedMessage message(r.grid);
    auto & raw = message.get_rcl_serialized_message();
    std::cin.read(reinterpret_cast<char *>(raw.buffer), r.grid);
    raw.buffer_length = r.grid;
    if (!std::cin) {return 3;}
    if (!r.now) {
      exec.reset(); optimizer.reset(); handler.reset(); pub.reset(); sub.reset(); map.reset(); node.reset();
      xt::random::seed(r.seed);
      node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("v3_probe");
      if (rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()) != RCL_RET_OK) {return 10;}
      node->declare_parameter("controller_frequency", 20.);
      map = local_map(3, 3);
      if (map->configure().label() != "inactive") {return 5;}
      handler = std::make_unique<mppi::ParametersHandler>(node);
      optimizer = std::make_unique<mppi::Optimizer>();
      optimizer->initialize(node, "FollowPath", map, handler.get());
      pub = rclcpp::create_publisher<Grid>(node, node->get_parameter("FollowPath.SocialGridCritic.topic").as_string(),
        rclcpp::QoS(1).best_effort());
      sub = node->create_subscription<Decision>("/social/decision", 1, [&](Decision::ConstSharedPtr d) {last = *d;});
      exec = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
      exec->add_node(node->get_node_base_interface());
      for (int i = 0; i < 2000 && !(pub->get_subscription_count() && sub->get_publisher_count()); ++i) {
        exec->spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      std::cout << "READY" << std::endl;
      continue;
    }
    if (rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), r.now) != RCL_RET_OK) {return 10;}
    auto & cost = *map->getCostmap();
    if (r.map) {
      if (cells.size() != size_t(cost.getSizeInCellsX())*cost.getSizeInCellsY()) {return 9;}
      cost.updateOrigin(r.origin_x, r.origin_y);
      std::copy(cells.begin(), cells.end(), reinterpret_cast<char *>(cost.getCharMap()));
    }
    const auto deadline = [] {return std::chrono::steady_clock::now() + std::chrono::seconds(5);};
    if (r.grid) {
      pub->publish(message);
      std::this_thread::sleep_for(std::chrono::microseconds(300));
    }
    exec->spin_some();
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = rclcpp::Time(r.now);
    pose.pose.position.x = r.x;
    pose.pose.position.y = r.y;
    pose.pose.orientation.z = std::sin(r.yaw/2);
    pose.pose.orientation.w = std::cos(r.yaw/2);
    nav_msgs::msg::Path plan;
    plan.header = pose.header;
    for (int i = 0; i < r.path; ++i) {
      auto p = pose;
      p.pose.position.x = route[2*i];
      p.pose.position.y = route[2*i+1];
      plan.poses.push_back(p);
    }
    geometry_msgs::msg::Twist speed;
    speed.linear.x = r.vx;
    speed.linear.y = r.vy;
    speed.angular.z = r.wz;
    geometry_msgs::msg::Pose goal;
    goal.position.x = r.goal_x;
    goal.position.y = r.goal_y;
    goal.orientation.w = 1.;
    const auto begin = std::chrono::steady_clock::now();
    try {
      speed = optimizer->evalControl(pose, speed, plan, goal, nullptr).twist;
    } catch (const std::exception &) {
      optimizer->reset();
      std::cout << "FAIL" << std::endl;
      continue;
    }
    const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-begin).count();
    for (const auto until = deadline(); rclcpp::Time(last.header.stamp).nanoseconds() != r.now;) {
      if (std::chrono::steady_clock::now() > until) {return 7;}
      exec->spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    std::cout << speed.linear.x << ' ' << speed.linear.y << ' ' << speed.angular.z << ' ' << took << ' ' << last.action << ' '
              << (last.escape.empty() ? "-" : last.escape) << ' ' << last.stuck_s << ' ' << last.risk << ' ' << last.risk_after << std::endl;
  }
  return 0;
}

int main(int argc, char ** argv)
{
  if (argc < 2 || !std::getenv("ROS_DOMAIN_ID") || std::atoi(std::getenv("ROS_DOMAIN_ID")) <= 0 ||
    !std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") ||
    std::string(std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE")) != "LOCALHOST") {return 2;}
  if (std::string(argv[1]) == "--scenes" || std::string(argv[1]) == "--live") {
    rclcpp::init(argc, argv);
    const int result = std::string(argv[1]) == "--live" ? run_live() : run_scenes();
    rclcpp::shutdown();
    return result;
  }
  std::ifstream input(argv[1], std::ios::binary | std::ios::ate);
  if (!input || input.tellg() <= 0) {return 3;}
  const bool moving = argc > 2 && std::string(argv[2]) == "moving";
  std::ifstream person(std::string(argv[1]) + ".xy");  // true position at each control step
  constexpr int frames = 111;
  rclcpp::SerializedMessage buffer(input.tellg() / (moving ? frames : 1));
  auto & bytes = buffer.get_rcl_serialized_message();
  bytes.buffer_length = input.tellg() / (moving ? frames : 1);
  input.seekg(0);
  input.read(reinterpret_cast<char *>(bytes.buffer), bytes.buffer_length);
  rclcpp::init(argc, argv);
  {
    Grid g;
    rclcpp::Serialization<Grid>().deserialize_message(&buffer, &g);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("v3_probe");
    node->declare_parameter("controller_frequency", 20.);
    auto map = local_map(6, 3);
    if (map->configure().label() != "inactive") {return 5;}
    mppi::ParametersHandler handler(node);
    mppi::Optimizer optimizer;
    optimizer.initialize(node, "FollowPath", map, &handler);
    auto pub = rclcpp::create_publisher<Grid>(node, "/test/v3_grid", rclcpp::QoS(1).best_effort());
    Decision last;
    auto sub = node->create_subscription<Decision>("/social/decision", 1,
      [&](Decision::ConstSharedPtr d) {last = *d;});
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node->get_node_base_interface());
    for (int i = 0; i < 100 && !pub->get_subscription_count(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!pub->get_subscription_count()) {return 4;}
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.orientation.w = 1.;
    pose.pose.position.x = .06;
    auto goal = pose.pose;
    goal.position.x = 6.;
    nav_msgs::msg::Path plan;
    plan.header = pose.header;
    for (int i = 0; i < 47; ++i) {
      auto p = pose;
      p.pose.position.x += .03*i;
      plan.poses.push_back(p);
    }
    geometry_msgs::msg::Twist speed;
    speed.linear.x = .4;
    Grid blank = g;
    blank.forecasts.clear();
    std::fill(blank.data.begin(), blank.data.end(), 0);
    double base = 0., response = 0.;
    double yaw = 0., min_distance = 100., first_slow = -1., lowest_speed = 1., last_slow = -1.;
    auto tick = std::chrono::steady_clock::now();
    for (int i = 0; i < 24 + (moving ? frames : 18); ++i) {
      if (moving) {
        std::this_thread::sleep_until(tick);
        tick += std::chrono::milliseconds(50);
      }
      const int frame = i-24;
      if (moving && frame > 0) {
        if (!input.read(reinterpret_cast<char *>(bytes.buffer), bytes.buffer_length)) {return 6;}
        rclcpp::Serialization<Grid>().deserialize_message(&buffer, &g);
      }
      auto & msg = i < 24 ? blank : g;
      msg.header.stamp = node->now()-rclcpp::Duration::from_seconds(.146);
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
      exec.spin_some();
      speed = optimizer.evalControl(pose, speed, plan, goal, nullptr).twist;
      exec.spin_some();
      if (i >= 16 && i < 24) {base += speed.linear.x/8;}
      if (i >= 34 && i < 42) {response += speed.linear.x/8;}
      if (moving && frame >= 0) {
        auto & p = pose.pose.position;
        const double t = frame*.05;
        double x, y;
        if (!(person >> x >> y)) {return 7;}
        min_distance = std::min(min_distance, std::hypot(x-p.x, y-p.y));
        if (speed.linear.x < .35 && first_slow < 0) {first_slow = t;}
        if (speed.linear.x < .35) {last_slow = t;}
        lowest_speed = std::min(lowest_speed, speed.linear.x);
        p.x += .05*(speed.linear.x*std::cos(yaw)-speed.linear.y*std::sin(yaw));
        p.y += .05*(speed.linear.x*std::sin(yaw)+speed.linear.y*std::cos(yaw));
        yaw += speed.angular.z*.05;
        pose.pose.orientation.z = std::sin(yaw/2);
        pose.pose.orientation.w = std::cos(yaw/2);
        for (size_t j = 0; j < plan.poses.size(); ++j) {
          plan.poses[j].pose.position.x = p.x + .03*j;
        }
      }
    }
    std::cout << "RESULT " << base << " " << response << " " << last.action << " "
              << last.ttc_s << " " << last.tcpa_s << " " << last.dcpa_m << " "
              << last.hypothesis << std::endl;
    if (moving) {
      std::cout << "MOVING " << first_slow << " " << min_distance << " "
                << lowest_speed << " " << speed.linear.x << " "
                << last_slow << " " << pose.pose.position.x << std::endl;
    }
    map->cleanup();
  }
  rclcpp::shutdown();
}
