#!/usr/bin/env bash
set -u
pkill -INT -f 'ros2 launch dynamuhsim_navigation' 2>/dev/null || true
sleep 1
pkill -TERM -f 'jetson_bridge\.service|micro_ros_agent|sllidar_node|ydlidar_ros2_driver|realsense2_camera|mecanum_odom_node|adaptive_odometry_node|odometry_supervisor_node|scan_range_filter_node|cmd_mux_node|traversability|ground_grid|slam_toolbox|map_server|amcl|bt_navigator|controller_server|planner_server|smoother_server|behavior_server|velocity_smoother|collision_monitor|waypoint_follower|route_server|opennav_docking|lifecycle_manager|ekf_node|robot_state_publisher|dynamuhsim_social|human_tracker|leg_pose_tracker|cvm_predictor|human_scan_filter|human_cloud_filter' 2>/dev/null || true
sleep 1
pkill -KILL -f 'jetson_bridge\.service|micro_ros_agent|sllidar_node|ydlidar_ros2_driver|realsense2_camera|mecanum_odom_node|adaptive_odometry_node|odometry_supervisor_node|scan_range_filter_node|cmd_mux_node|traversability|ground_grid|slam_toolbox|map_server|amcl|bt_navigator|controller_server|planner_server|smoother_server|behavior_server|velocity_smoother|collision_monitor|waypoint_follower|route_server|opennav_docking|lifecycle_manager|ekf_node|robot_state_publisher|dynamuhsim_social|human_tracker|leg_pose_tracker|cvm_predictor|human_scan_filter|human_cloud_filter' 2>/dev/null || true
rm -f /dev/shm/fastrtps_* 2>/dev/null || true
echo "Cleaned all ROS/Bridge processes and /dev/shm/fastrtps_*"
