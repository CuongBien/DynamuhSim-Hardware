#!/usr/bin/env bash
set -eo pipefail
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
source "$HOME/dynamuhsim_uros_agent_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_agent_ws/install/local_setup.bash"
source "$HOME/ydlidar_ros2_ws/install/local_setup.bash"
source "$HOME/sllidar_ros2_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_ros2_ws/install/local_setup.bash"

exec ros2 launch dynamuhsim_navigation slam.launch.py \
  odom_source:=wheel_ekf \
  use_agent:=true \
  use_lidar:=false \
  use_slam_scan_filter:=false \
  use_depth_costmap:=false \
  use_traversability_safety:=false \
  external_command_owner:=false \
  enable_motor_output:=true \
  auto_authorize_nav:=true \
  rviz:=false \
  "$@"
