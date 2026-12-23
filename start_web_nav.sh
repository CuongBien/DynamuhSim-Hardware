#!/usr/bin/env bash
set -eo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  cat <<'USAGE'
Usage: bash start_web_nav.sh [MAP.yaml [KEEPOUT.yaml]] [name:=value ...]
  drive_mode:=mecanum      MPPI Omni, lateral motion enabled (default)
  drive_mode:=diff_drive   MPPI DiffDrive, lateral motion locked to zero
  social_mode:=off         Baseline navigation (default)
  social_mode:=shadow      Show AI predictions without feeding MPPI
  social_mode:=mppi        Feed AI predictions into MPPI for either drive mode
  social_planning:=grid    Use predictive with full52 and mppi for V3
  social_profile:=full52   Full52 1.2 s (default) or eth for 4.8 s forecasts
  social_source:=yolo_rgbd YOLO + aligned depth (default), fused (LiDAR+RGB-D EKF), or depth
  rviz:=true              Open prediction demo view when social is enabled
Stop with Ctrl+C before switching modes. See docs/E09_DEPTH_STGCNN.md.
USAGE
  exit 0
fi
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
for ws in dynamuhsim_uros_agent_ws dynamuhsim_agent_ws ydlidar_ros2_ws sllidar_ros2_ws; do
  if [[ -f "$HOME/$ws/install/local_setup.bash" ]]; then
    source "$HOME/$ws/install/local_setup.bash"
  fi
done
ROBOT_WS="${DYNAMUHSIM_WS:-$HOME/dynamuhsim_rooms_ws}"
[[ -f "$ROBOT_WS/install/local_setup.bash" ]] || ROBOT_WS="$HOME/dynamuhsim_ros2_ws"
source "$ROBOT_WS/install/local_setup.bash"
# Keep DDS discovery on the Jetson: the website reaches ROS only through the HTTP bridge,
# so nothing needs to cross the (2.4 GHz hotspot) Wi-Fi. Export SUBNET in *every* terminal
# (robot stack and jetson_bridge) only when a remote ROS tool such as RViz must connect.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
for arg in "$@"; do
  if [[ "$arg" == social_planning:=predictive ]]; then
    social_share="$(ros2 pkg prefix --share mecanum_social_grid)"
    if [[ ! -f "$social_share/msg/SocialDecision.msg" ]]; then
      echo "V3 is missing from $ROBOT_WS. Set DYNAMUHSIM_WS to the workspace built by setup_social.sh." >&2
      exit 1
    fi
  fi
  if [[ "$arg" == social_profile:=eth ]]; then
    social_share="$(ros2 pkg prefix --share mecanum_social_grid)"
    if [[ ! -s "$social_share/model/stgcnn_eth.onnx" ]]; then
      echo "ETH is missing from $ROBOT_WS. Set DYNAMUHSIM_WS to the workspace built by setup_social.sh." >&2
      exit 1
    fi
  fi
done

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
