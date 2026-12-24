// Closed loop of the real Jazzy MPPI optimizer and the social critic. No driver, no cmd_vel publisher.
// Input: serialized TimedGrid per 50 ms and the true person position. Output: one row per step.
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
  std::ifstream input(argv[1], std::ios::binary);
  uint32_t frames = 0;
  double age = 0.;
  input.read(reinterpret_cast<char *>(&frames), 4);
  input.read(reinterpret_cast<char *>(&age), 8);
  if (!input || !frames || frames > 1000) {return 3;}
  rclcpp::init(argc, argv);
  int code = 0;
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("social_loop");
    node->declare_parameter("controller_frequency", 20.);
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("social_loop_local");
    map->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
    map->set_parameters({
      rclcpp::Parameter("footprint", "[[0.1275, 0.110], [0.1275, -0.110], [-0.1275, -0.110], [-0.1275, 0.110]]"),
      rclcpp::Parameter("footprint_padding", 0.02),
      rclcpp::Parameter("global_frame", "odom"), rclcpp::Parameter("origin_x", -2.),
      rclcpp::Parameter("origin_y", -2.), rclcpp::Parameter("width", 10),
      rclcpp::Parameter("height", 4), rclcpp::Parameter("resolution", 0.05),
      rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"})});
    if (map->configure().label() != "inactive") {return 5;}
    mppi::ParametersHandler handler(node);
    mppi::Optimizer optimizer;
    optimizer.initialize(node, "FollowPath", map, &handler);
    auto pub = rclcpp::create_publisher<Grid>(node, "/test/social_grid", rclcpp::QoS(1).best_effort());
    Decision last;
    auto sub = node->create_subscription<Decision>("/social/decision", 1,
      [&](Decision::ConstSharedPtr d) {last = *d;});
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node->get_node_base_interface());
    for (int i = 0; i < 100 && !pub->get_subscription_count(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.orientation.w = 1.;
    geometry_msgs::msg::Pose goal = pose.pose;
    goal.position.x = 7.;
    geometry_msgs::msg::Twist speed;
    speed.linear.x = .4;
    double yaw = 0.;
    auto tick = std::chrono::steady_clock::now();
    for (uint32_t k = 0; k < frames; ++k) {
      double person[2];
      uint32_t size = 0;
      input.read(reinterpret_cast<char *>(person), 16);
      input.read(reinterpret_cast<char *>(&size), 4);
      if (!input || size > 1000000) {code = 6; break;}
      rclcpp::SerializedMessage buffer(size);
      auto & bytes = buffer.get_rcl_serialized_message();
      bytes.buffer_length = size;
      input.read(reinterpret_cast<char *>(bytes.buffer), size);
      Grid g;
      rclcpp::Serialization<Grid>().deserialize_message(&buffer, &g);
      std::this_thread::sleep_until(tick);
      tick += std::chrono::milliseconds(50);
      g.header.stamp = node->now()-rclcpp::Duration::from_seconds(age);
      pub->publish(g);
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
      exec.spin_some();
      nav_msgs::msg::Path plan;
      plan.header = pose.header;
      auto & p = pose.pose.position;
      for (int i = 0; i < 50; ++i) {  // straight corridor route, 1.5 m ahead of the robot
        auto q = pose;
        q.pose.orientation = geometry_msgs::msg::Quaternion();
        q.pose.orientation.w = 1.;
        q.pose.position.x = p.x + .03*i;
        q.pose.position.y = 0.;
        plan.poses.push_back(q);
      }
      const auto start = std::chrono::steady_clock::now();
      speed = optimizer.evalControl(pose, speed, plan, goal, nullptr).twist;
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count();
      exec.spin_some();
      std::cout << "STEP " << k*.05 << " " << p.x << " " << p.y << " " << yaw << " " << speed.linear.x << " "
                << speed.linear.y << " " << person[0] << " " << person[1] << " " << (last.action.empty() ? "NONE" : last.action) << " "
                << last.conflict_probability << " " << last.person_left_probability << " " << ms << "\n";
      p.x += .05*(speed.linear.x*std::cos(yaw)-speed.linear.y*std::sin(yaw));
      p.y += .05*(speed.linear.x*std::sin(yaw)+speed.linear.y*std::cos(yaw));
      yaw += speed.angular.z*.05;
      pose.pose.orientation.z = std::sin(yaw/2);
      pose.pose.orientation.w = std::cos(yaw/2);
    }
    map->cleanup();
  }
  rclcpp::shutdown();
  return code;
}
