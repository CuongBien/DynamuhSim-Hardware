// ROS graph test only. Runs Jazzy MPPI in memory, without a command publisher.
#include <fstream>
#include <iostream>
#include <thread>
#include "nav2_mppi_controller/optimizer.hpp"
#include "mecanum_social_grid/msg/timed_grid.hpp"
#include "mecanum_social_grid/msg/social_decision.hpp"

using Grid = mecanum_social_grid::msg::TimedGrid;
using Decision = mecanum_social_grid::msg::SocialDecision;

int main(int argc, char ** argv)
{
  if (argc < 2 || !std::getenv("ROS_DOMAIN_ID") || std::atoi(std::getenv("ROS_DOMAIN_ID")) <= 0 ||
    !std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") ||
    std::string(std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE")) != "LOCALHOST") {return 2;}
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
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("v3_local");
    map->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
    map->set_parameters({
      rclcpp::Parameter("footprint", "[[0.1275, 0.110], [0.1275, -0.110], [-0.1275, -0.110], [-0.1275, 0.110]]"),
      rclcpp::Parameter("footprint_padding", 0.02),
      rclcpp::Parameter("global_frame", "odom"), rclcpp::Parameter("origin_x", -1.5),
      rclcpp::Parameter("origin_y", -1.5), rclcpp::Parameter("width", 6),
      rclcpp::Parameter("height", 3), rclcpp::Parameter("resolution", 0.03),
      rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"})});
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
