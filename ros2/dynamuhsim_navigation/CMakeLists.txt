cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters sample_consensus segmentation)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

ament_python_install_package(dynamuhsim_control)

add_executable(rgbd_obstacle_cloud_node src/rgbd_obstacle_cloud_node.cpp)
target_include_directories(rgbd_obstacle_cloud_node PRIVATE ${PCL_INCLUDE_DIRS})
ament_target_dependencies(rgbd_obstacle_cloud_node
  diagnostic_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  tf2_ros
  pcl_conversions
  pcl_ros
)
target_link_libraries(rgbd_obstacle_cloud_node ${PCL_LIBRARIES})

add_library(traversability_layer SHARED src/traversability_layer.cpp)
target_compile_features(traversability_layer PRIVATE cxx_std_17)
ament_target_dependencies(traversability_layer nav2_costmap_2d nav_msgs pluginlib rclcpp tf2_ros)
pluginlib_export_plugin_description_file(nav2_costmap_2d traversability_layer.xml)
install(TARGETS traversability_layer LIBRARY DESTINATION lib)

install(
  TARGETS rgbd_obstacle_cloud_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/cmd_vel_bridge_node.py scripts/cmd_mux_node.py scripts/planner_goal_node.py
           scripts/first_navigation_trial.py
           scripts/offline_tf_sanitizer.py
           scripts/offline_run_recorder.py
           scripts/adaptive_odometry_node.py
           scripts/offline_rgbd_sync_node.py
           scripts/scan_range_filter_node.py
           scripts/run_offline_slam_eval.py
           scripts/evaluate_slam_runs.py
           scripts/evaluate_traversability_bag.py
           scripts/room_marker_node.py
           scripts/mark_room.py
           scripts/navigate_to_room.py
           scripts/goal_snapshot_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch maps rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(traversability_grid_test tests/test_traversability_grid.cpp)
  target_include_directories(traversability_grid_test PRIVATE src)
  target_compile_features(traversability_grid_test PRIVATE cxx_std_17)
  target_compile_options(traversability_grid_test PRIVATE
    "$<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>")
  add_test(NAME traversability_grid_test COMMAND traversability_grid_test)
endif()

ament_package()
