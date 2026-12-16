#!/usr/bin/env bash
set -eo pipefail
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
source "$HOME/dynamuhsim_uros_agent_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_agent_ws/install/local_setup.bash"
source "$HOME/ydlidar_ros2_ws/install/local_setup.bash"
source "$HOME/sllidar_ros2_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_ros2_ws/install/local_setup.bash"

DEFAULT_MAP="$HOME/maps/school_integrated_01.yaml"
if [[ $# -ge 1 && "$1" != *":="* ]]; then
  MAP_YAML="$1"
  shift
elif [[ -f "$DEFAULT_MAP" ]]; then
  MAP_YAML="$DEFAULT_MAP"
else
  MAP_YAML="$(ros2 pkg prefix dynamuhsim_navigation)/share/dynamuhsim_navigation/maps/room.yaml"
fi

if [[ ! -f "$MAP_YAML" ]]; then
  echo "Map YAML not found: $MAP_YAML" >&2
  echo "Available maps in $HOME/maps:" >&2
  ls -1 "$HOME/maps"/*.yaml 2>/dev/null || true
  exit 1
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

echo "Starting Website Navigation stack:"
echo "  map: $MAP_YAML"
[[ ${#EXTRA_ARGS[@]} -gt 0 ]] && echo "  ${EXTRA_ARGS[*]}"

exec ros2 launch dynamuhsim_navigation navigation.launch.py \
  "map:=$MAP_YAML" \
  odom_source:=wheel_ekf \
  use_agent:=true \
  use_lidar:=true \
  use_camera:=true \
  use_depth_costmap:=false \
  use_traversability_costmap:=false \
  use_traversability_safety:=false \
  traversability_strict:=false \
  use_visual_odom:=false \
  external_command_owner:=true \
  rviz:=false \
  "${EXTRA_ARGS[@]}" \
  "$@"
