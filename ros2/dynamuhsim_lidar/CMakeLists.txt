cmake_minimum_required(VERSION 3.16)
project(dynamuhsim_lidar)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz udev
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
