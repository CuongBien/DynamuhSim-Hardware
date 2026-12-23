#!/usr/bin/env bash
set -eo pipefail
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
source "$HOME/dynamuhsim_uros_agent_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_agent_ws/install/local_setup.bash"
source "$HOME/ydlidar_ros2_ws/install/local_setup.bash"
source "$HOME/sllidar_ros2_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_ros2_ws/install/local_setup.bash"
# Keep DDS discovery on the Jetson: the website reaches ROS only through the HTTP bridge,
# so nothing needs to cross the (2.4 GHz hotspot) Wi-Fi. Export SUBNET in *every* terminal
# (robot stack and jetson_bridge) only when a remote ROS tool such as RViz must connect.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

exec ros2 launch dynamuhsim_navigation slam.launch.py \
  odom_source:=wheel_ekf \
  use_agent:=true \
  use_lidar:=true \
  use_slam_scan_filter:=true \
  use_depth_costmap:=false \
  use_traversability_safety:=false \
  traversability_strict:=false \
  use_visual_odom:=false \
  external_command_owner:=true \
  rviz:=false \
  "$@"
