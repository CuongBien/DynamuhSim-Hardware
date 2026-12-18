#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RELEASE_DIR="${DYNAMUHSIM_RELEASE_DIR:-$(cd "$SCRIPT_DIR/.." && pwd)}"
MODE="quick"

case "${1:-}" in
  --quick|"")
    MODE="quick"
    ;;
  --live)
    MODE="live"
    ;;
  --idle-only)
    MODE="idle"
    ;;
  *)
    echo "Usage: $0 [--quick|--live|--idle-only]" >&2
    exit 2
    ;;
esac

if [[ "$MODE" == "idle" ]]; then
  if pgrep -f 'ros2 launch dynamuhsim_|controller_server|cmd_vel_bridge_node' >/dev/null 2>&1; then
    if [[ -f /opt/ros/jazzy/setup.bash && -f "$RELEASE_DIR/ros2_ws/install/local_setup.bash" ]]; then
      set +u
      unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
      export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
      source /opt/ros/jazzy/setup.bash
      source "$RELEASE_DIR/ros2_ws/install/local_setup.bash"
      if timeout 5 ros2 topic echo --once /cmd_vel_mux --field linear.x >/tmp/.dynamuhsim_idle_vx 2>/dev/null; then
        VX=$(cat /tmp/.dynamuhsim_idle_vx || echo "0")
        rm -f /tmp/.dynamuhsim_idle_vx
        if python3 -c "import sys; sys.exit(0 if abs(float('${VX:-0}')) <= 0.02 else 1)"; then
          exit 0
        fi
        echo "Robot linear.x=$VX is non-zero" >&2
        exit 1
      fi
      rm -f /tmp/.dynamuhsim_idle_vx
    fi
  fi
  exit 0
fi

for req in \
  "$RELEASE_DIR/manifest.json" \
  "$RELEASE_DIR/ros2_ws/install/local_setup.bash" \
  "$RELEASE_DIR/scripts/start_robot.sh"; do
  if [[ ! -f "$req" ]]; then
    echo "Missing required release file: $req" >&2
    exit 1
  fi
done

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
source /opt/ros/jazzy/setup.bash
for overlay in \
  "$HOME/dynamuhsim_uros_agent_ws/install/local_setup.bash" \
  "$HOME/dynamuhsim_agent_ws/install/local_setup.bash"; do
  if [[ -f "$overlay" ]]; then
    source "$overlay"
  fi
done
source "$RELEASE_DIR/ros2_ws/install/local_setup.bash"

ros2 pkg prefix dynamuhsim_navigation >/dev/null
ros2 pkg prefix dynamuhsim_perception >/dev/null
ros2 pkg prefix dynamuhsim_perception_msgs >/dev/null

PERCEP_LIB="$(ros2 pkg prefix dynamuhsim_perception)/lib/dynamuhsim_perception"
for exe in dynamic_perception_node sensor_fusion_node; do
  if [[ ! -x "$PERCEP_LIB/$exe" ]]; then
    echo "Missing perception executable: $PERCEP_LIB/$exe" >&2
    exit 1
  fi
done

if [[ "$MODE" == "live" ]]; then
  if ! pgrep -f 'robot_state_publisher|micro_ros_agent|controller_server' >/dev/null 2>&1; then
    echo "Live check failed: core ROS 2 processes are not running" >&2
    exit 1
  fi
  timeout 8 ros2 topic info /tf >/dev/null
fi

echo "Healthcheck passed ($MODE) for $RELEASE_DIR"
