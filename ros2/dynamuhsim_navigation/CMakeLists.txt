cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters sample_consensus segmentation)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

ament_python_install_package(dynamuhsim_control)

add_executable(rgbd_obstacle_cloud_node src/rgbd_obstacle_cloud_node.cpp)
target_include_directories(rgbd_obstacle_cloud_node PRIVATE ${PCL_INCLUDE_DIRS})
ament_target_dependencies(rgbd_obstacle_cloud_node
  diagnostic_msgs
  rclcpp
  sensor_msgs
  tf2_ros
  pcl_conversions
  pcl_ros
)
target_link_libraries(rgbd_obstacle_cloud_node ${PCL_LIBRARIES})

install(
  TARGETS rgbd_obstacle_cloud_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/cmd_vel_bridge_node.py scripts/planner_goal_node.py
           scripts/first_navigation_trial.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch maps rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
