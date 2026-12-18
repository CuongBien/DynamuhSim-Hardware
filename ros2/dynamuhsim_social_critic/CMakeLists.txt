cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_social_critic)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(dynamuhsim_perception_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED src/social_prediction_critic.cpp src/winding_critic.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
# Cùng mức tối ưu với nav2_mppi_controller. Nếu plugin crash khi nạp (lệch ABI xtensor/xsimd),
# xem AI4Robotics docs/DEBUG.md, mục "Critic crash khi nạp".
target_compile_options(${PROJECT_NAME} PRIVATE -O3)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp pluginlib nav2_mppi_controller nav2_costmap_2d dynamuhsim_perception_msgs
  nav_msgs std_msgs visualization_msgs)

pluginlib_export_plugin_description_file(nav2_mppi_controller social_critic.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Test phần toán thuần (header-only), không cần ROS đang chạy.
  ament_add_gtest(test_social_cost test/test_social_cost.cpp)
  target_include_directories(test_social_cost PRIVATE include)
  ament_add_gtest(test_winding_cost test/test_winding_cost.cpp)
  target_include_directories(test_winding_cost PRIVATE include)
  ament_add_gtest(test_intent_grid test/test_intent_grid.cpp)
  target_include_directories(test_intent_grid PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_package()
