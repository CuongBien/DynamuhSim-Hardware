#!/usr/bin/env bash
# Kiểm tra phần cứng trên Jetson, xuất CSV. Xem README.md cùng thư mục.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo "Cần ROS 2 Jazzy (/opt/ros/jazzy)." >&2; exit 2; }
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
for w in "$HOME/dynamuhsim_uros_agent_ws" "$HOME/dynamuhsim_agent_ws" "$HOME/ydlidar_ros2_ws" \
         "$HOME/sllidar_ros2_ws" "${DYNAMUHSIM_WS:-$HOME/dynamuhsim_ros2_ws}"; do
  if [[ -f "$w/install/local_setup.bash" ]]; then source "$w/install/local_setup.bash"; fi
done
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
exec /usr/bin/python3 "$here/hw_check.py" "$@"
