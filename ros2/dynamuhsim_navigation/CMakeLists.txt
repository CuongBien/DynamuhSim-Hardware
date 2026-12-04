cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(dynamuhsim_control)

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
