#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RELEASE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
OTA_CURRENT="${DYNAMUHSIM_OTA_CURRENT:-/opt/dynamuhsim/current}"

if [[ -f "$OTA_CURRENT/ros2_ws/install/local_setup.bash" ]]; then
  ROS2_INSTALL="$OTA_CURRENT/ros2_ws/install"
else
  ROS2_INSTALL="$RELEASE_DIR/ros2_ws/install"
fi

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

source /opt/ros/jazzy/setup.bash
for overlay in \
  "$HOME/dynamuhsim_uros_agent_ws/install/local_setup.bash" \
  "$HOME/dynamuhsim_agent_ws/install/local_setup.bash" \
  "$HOME/ydlidar_ros2_ws/install/local_setup.bash" \
  "$HOME/sllidar_ros2_ws/install/local_setup.bash"; do
  if [[ -f "$overlay" ]]; then
    source "$overlay"
  fi
done
source "$ROS2_INSTALL/local_setup.bash"

MODE="nav"
if [[ $# -ge 1 && "$1" != *":="* && "$1" != *.yaml ]]; then
  case "$1" in
    nav|slam|perception)
      MODE="$1"
      shift
      ;;
  esac
fi

if [[ "$MODE" == "perception" ]]; then
  exec ros2 launch dynamuhsim_perception dynamic_perception.launch.py rviz:=false "$@"
fi

if [[ "$MODE" == "slam" ]]; then
  exec ros2 launch dynamuhsim_navigation slam.launch.py \
    odom_source:=wheel_ekf \
    use_agent:=true \
    use_lidar:=true \
    use_slam_scan_filter:=true \
    use_depth_costmap:=false \
    use_traversability_safety:=false \
    traversability_strict:=false \
    use_visual_odom:=false \
    external_command_owner:=false \
    auto_authorize_nav:=true \
    rviz:=false \
    "$@"
fi

DEFAULT_MAP="$HOME/maps/school_corridor_v2.yaml"
if [[ $# -ge 1 && "$1" != *":="* ]]; then
  MAP_YAML="$1"
  shift
elif [[ -f "$DEFAULT_MAP" ]]; then
  MAP_YAML="$DEFAULT_MAP"
else
  MAP_YAML="$(ros2 pkg prefix dynamuhsim_navigation)/share/dynamuhsim_navigation/maps/room.yaml"
fi

EXTRA_ARGS=()
KEEPOUT_YAML="${MAP_YAML%.yaml}_keepout.yaml"
if [[ $# -ge 1 && "$1" != *":="* ]]; then
  KEEPOUT_YAML="$1"
  shift
fi
if [[ -f "$KEEPOUT_YAML" ]]; then
  EXTRA_ARGS+=("keepout_mask:=$KEEPOUT_YAML")
fi

exec ros2 launch dynamuhsim_navigation navigation.launch.py \
  "map:=$MAP_YAML" \
  odom_source:=wheel_ekf \
  use_agent:=true \
  use_lidar:=true \
  use_camera:=true \
  use_depth_costmap:=true \
  use_traversability_costmap:=true \
  use_traversability_safety:=false \
  traversability_strict:=false \
  use_visual_odom:=false \
  enable_motor_output:=true \
  auto_authorize_nav:=true \
  external_command_owner:=false \
  rviz:=false \
  "${EXTRA_ARGS[@]}" \
  "$@"
