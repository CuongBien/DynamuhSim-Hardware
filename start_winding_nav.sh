#!/usr/bin/env bash
# Nav2 nội bộ + Winding Through trên map hành lang (cấu hình như README E09 mục 3.1, MPPI DiffDrive).
# Terminal 2 vẫn phải chạy E09 perception (nguồn /perception/human_detections):
#   ros2 launch dynamuhsim_perception dynamic_perception.launch.py rviz:=true
# Xem ý định người + phía vượt (WindingCritic): RVIZ=true ./start_winding_nav.sh ... (mở rviz/winding_demo.rviz)
#   hoặc: ros2 topic echo /social/intent_decision
# Dùng:
#   ./start_winding_nav.sh [social_mode] [launch args...]
#   social_mode: off (R0) | social (R2) | winding_paper (R3) | winding (R4, mặc định)
# Ví dụ: ./start_winding_nav.sh winding_paper social_log_dir:=$HOME/runs/R3_head_on_01
set -eo pipefail
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
bash "$(dirname "$0")/stop_robot.sh"
source /opt/ros/jazzy/setup.bash
source "$HOME/dynamuhsim_uros_agent_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_agent_ws/install/local_setup.bash"
source "$HOME/sllidar_ros2_ws/install/local_setup.bash"
source "$HOME/dynamuhsim_ros2_ws/install/local_setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

SOCIAL_MODE="winding"
if [[ $# -ge 1 && "$1" != *":="* ]]; then
  SOCIAL_MODE="$1"
  shift
fi
MAP_YAML="${MAP_YAML:-$HOME/maps/school_corridor_v2.yaml}"
KEEPOUT_YAML="${KEEPOUT_YAML:-${MAP_YAML%.yaml}_keepout.yaml}"
EXTRA_ARGS=()
[[ -f "$KEEPOUT_YAML" ]] && EXTRA_ARGS+=("keepout_mask:=$KEEPOUT_YAML")

echo "Winding navigation: social_mode=$SOCIAL_MODE map=$MAP_YAML ${EXTRA_ARGS[*]}"
exec ros2 launch dynamuhsim_navigation navigation.launch.py \
  "map:=$MAP_YAML" \
  odom_source:=wheel_ekf \
  use_agent:=true \
  use_lidar:=true \
  use_camera:=true \
  use_depth_costmap:=true \
  use_traversability_costmap:=true \
  use_traversability_safety:=false \
  enable_motor_output:=true \
  auto_authorize_nav:=true \
  drive_model:=diff \
  "social_mode:=$SOCIAL_MODE" \
  "rviz:=${RVIZ:-false}" \
  "rviz_config:=$(ros2 pkg prefix --share dynamuhsim_navigation)/rviz/winding_demo.rviz" \
  "${EXTRA_ARGS[@]}" \
  "$@"
