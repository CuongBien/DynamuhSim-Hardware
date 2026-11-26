cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_bringup)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/mecanum_odom_node.py
    scripts/test_wheel_odom.py
    scripts/vo_quality_gate_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
