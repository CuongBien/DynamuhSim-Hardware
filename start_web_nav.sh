#!/usr/bin/env bash
set -eo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  cat <<'USAGE'
Usage: bash start_web_nav.sh [MAP.yaml [KEEPOUT.yaml]] [name:=value ...]
  drive_mode:=mecanum      MPPI Omni, lateral motion enabled (default)
  drive_mode:=diff_drive   MPPI DiffDrive, lateral motion locked to zero
  social_mode:=off         Baseline navigation without AI
  social_mode:=shadow      Show AI predictions without feeding MPPI
  social_mode:=mppi        Feed AI predictions into MPPI for either drive mode (default)
  social_planning:=predictive early yielding and passing (default with mppi, except eth), or grid
  social_profile:=dual     Full52 + ETH, 4.8 s with uncertainty (default), full52, cv8 constant velocity,
                           tutr, imm, full52_robust or tutr_robust 1.2 s with the V3 planner,
                           or eth 4.8 s (grid only)
  social_profile:=jmid diffusion network that forecasts the whole group at once, 20 joint scenarios
  social_profile:=near_far Full52 for acting now, far STGCNN trained on THÖR-MAGNI for planning ahead
  social_source:=fused     LiDAR + YOLO RGB-D tracking (default), yolo_rgbd, or depth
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
# Without DYNAMUHSIM_WS take the first workspace that has V3 built, starting with the
# default of setup_social.sh, so an older rooms build is never picked up by accident.
ROBOT_WS="${DYNAMUHSIM_WS:-}"
if [[ -z "$ROBOT_WS" ]]; then
  for ws in "$HOME/dynamuhsim_ros2_ws" "$HOME/dynamuhsim_rooms_ws"; do
    if [[ -f "$ws/install/local_setup.bash" ]]; then
      ROBOT_WS="${ROBOT_WS:-$ws}"
      if [[ -f "$ws/install/mecanum_social_grid/share/mecanum_social_grid/msg/SocialDecision.msg" ]]; then
        ROBOT_WS="$ws"
        break
      fi
    fi
  done
fi
if [[ ! -f "$ROBOT_WS/install/local_setup.bash" ]]; then
  echo "No built workspace${ROBOT_WS:+ at $ROBOT_WS}. Run: bash setup_social.sh" >&2
  exit 1
fi
source "$ROBOT_WS/install/local_setup.bash"
# Keep DDS discovery on the Jetson: the website reaches ROS only through the HTTP bridge,
# so nothing needs to cross the (2.4 GHz hotspot) Wi-Fi. Export SUBNET in *every* terminal
# (robot stack and jetson_bridge) only when a remote ROS tool such as RViz must connect.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

# Last occurrence wins, as in ros2 launch.
option() {
  local key="$1" value="$2" arg
  shift 2
  for arg in "$@"; do
    if [[ "$arg" == "$key":=* ]]; then value="${arg#*:=}"; fi
  done
  printf '%s' "$value"
}
SOCIAL_MODE="$(option social_mode mppi "$@")"
SOCIAL_SOURCE="$(option social_source fused "$@")"
SOCIAL_PROFILE="$(option social_profile dual "$@")"
SOCIAL_PLANNING=grid
if [[ "$SOCIAL_MODE" == mppi && "$SOCIAL_PROFILE" != eth ]]; then SOCIAL_PLANNING=predictive; fi
SOCIAL_PLANNING="$(option social_planning "$SOCIAL_PLANNING" "$@")"
if [[ "$SOCIAL_MODE" != off ]]; then
  social_share="$(ros2 pkg prefix --share mecanum_social_grid)" || social_share=""
  if [[ "$SOCIAL_PLANNING" == predictive && ! -f "$social_share/msg/SocialDecision.msg" ]]; then
    echo "V3 is missing from $ROBOT_WS. Run bash setup_social.sh, or set DYNAMUHSIM_WS to the workspace it built." >&2
    echo "Baseline navigation without AI: add social_mode:=off" >&2
    exit 1
  fi
  if [[ "$SOCIAL_PROFILE" =~ ^(dual|eth)$ && ! -s "$social_share/model/stgcnn_eth.onnx" ]]; then
    echo "ETH is missing from $ROBOT_WS. Set DYNAMUHSIM_WS to the workspace built by setup_social.sh." >&2
    exit 1
  fi
  declare -A weights=([near_far]=stgcnn_far.onnx [jmid]=jmid.onnx [tutr]=tutr.onnx [full52_robust]=stgcnn_robust.onnx [tutr_robust]=tutr_robust.onnx)
  if [[ -n "${weights[$SOCIAL_PROFILE]:-}" && ! -s "$social_share/model/${weights[$SOCIAL_PROFILE]}" ]]; then
    echo "${weights[$SOCIAL_PROFILE]} is missing from $ROBOT_WS. Set DYNAMUHSIM_WS to the workspace built by setup_social.sh." >&2
    exit 1
  fi
  if [[ "$SOCIAL_PROFILE" == imm && ! -s "$social_share/config/imm.yaml" ]]; then
    echo "imm.yaml is missing from $ROBOT_WS. Set DYNAMUHSIM_WS to the workspace built by setup_social.sh." >&2
    exit 1
  fi
  ENGINE="$(option yolo_engine_path "$HOME/.dynamuhsim/models/yolo26n_fp16.engine" "$@")"
  ENGINE="${ENGINE/#\~/$HOME}"
  if [[ "$SOCIAL_SOURCE" != depth && "$(option social_start_yolo true "$@")" == true && ! -f "$ENGINE" ]]; then
    echo "YOLO engine not found: $ENGINE. Build it, or add social_mode:=off for baseline navigation." >&2
    exit 1
  fi
fi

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
echo "  workspace: $ROBOT_WS"
echo "  social: mode=$SOCIAL_MODE source=$SOCIAL_SOURCE profile=$SOCIAL_PROFILE planning=$SOCIAL_PLANNING"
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
  "social_mode:=$SOCIAL_MODE" \
  "social_source:=$SOCIAL_SOURCE" \
  "social_planning:=$SOCIAL_PLANNING" \
  "social_profile:=$SOCIAL_PROFILE" \
  "${EXTRA_ARGS[@]}" \
  "$@"
