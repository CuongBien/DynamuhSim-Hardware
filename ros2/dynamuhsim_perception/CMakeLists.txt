cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(dynamuhsim_perception_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(${PROJECT_NAME}_core STATIC
  src/scan_processor.cpp
  src/object_detector.cpp
  src/object_tracker.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(dynamic_perception_node
  src/dynamic_perception_node.cpp
)
target_compile_features(dynamic_perception_node PRIVATE cxx_std_17)
target_link_libraries(dynamic_perception_node ${PROJECT_NAME}_core)
ament_target_dependencies(dynamic_perception_node
  dynamuhsim_perception_msgs
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

install(TARGETS ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
)
install(TARGETS dynamic_perception_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dynamuhsim_perception
    test/test_scan_processor.cpp
    test/test_object_detector.cpp
    test/test_object_tracker.cpp
  )
  if(TARGET test_dynamuhsim_perception)
    target_compile_features(test_dynamuhsim_perception PRIVATE cxx_std_17)
    target_link_libraries(test_dynamuhsim_perception ${PROJECT_NAME}_core)
  endif()
endif()

ament_package()
