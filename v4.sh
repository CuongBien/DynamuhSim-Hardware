#!/usr/bin/env bash
# Chạy toàn bộ DynamuhSim V4 từ thư mục ~. Xem: bash ~/v4.sh help
set -eo pipefail
# Bản trong repo dùng chính repo đó, bản chép ra ~ dùng thư mục mặc định.
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f "$REPO/setup_social.sh" ]]; then REPO="$HOME/DynamuhSim-Hardware-social-v4"; fi
source "$REPO/social_env.sh"  # chế độ AI và workspace, dùng chung cho web và terminal
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
MAPS="$HOME/maps"

usage() {
  cat <<'USAGE'
bash ~/v4.sh check               Kiểm tra cổng, camera, model, phiên đang chạy
bash ~/v4.sh stop                Dừng MỌI phiên robot và bridge trên Jetson
Quét bản đồ mới:
bash ~/v4.sh map TEN             T1: bật SLAM và RViz (BẬT MOTOR)
bash ~/v4.sh drive               T2: lái bằng bàn phím
bash ~/v4.sh mark                T3: đánh dấu phòng
bash ~/v4.sh save TEN            T3: lưu bản đồ khi T1 còn chạy
bash ~/v4.sh edit TEN            Mở lại để chỉnh vị trí phòng
Dùng bản đồ có sẵn, không cần web:
bash ~/v4.sh maps                Danh sách bản đồ
bash ~/v4.sh demo TEN            Motor tắt, xem AI dự đoán trên RViz
bash ~/v4.sh nav TEN             Nav2 và AI, gửi đích trong RViz (BẬT MOTOR)
bash ~/v4.sh room E2.104         Đi tới phòng đã đánh dấu
Điều khiển từ website trên laptop:
bash ~/v4.sh web TEN             T1: Nav2 và AI, chờ lệnh từ web
bash ~/v4.sh bridge MODE         T2: MODE = readonly, manual hoặc control
bash ~/v4.sh ai                  Xem AI đang chạy ở chế độ nào (web hay terminal) và quyết định của nó
Lệnh web và nav dùng cùng một chế độ AI, đặt ở social_env.sh. Thêm tham số ở cuối để đổi riêng một lần chạy:
  bash ~/v4.sh web e2_tang1_01 social_profile:=near_far
  bash ~/v4.sh web e2_tang1_01 rviz:=true      web, và mở RViz trên màn hình Jetson để xem qua RustDesk
USAGE
}
fail() { echo "Lỗi: $*" >&2; exit 1; }
run() { if [[ -n "${V4_DRY:-}" ]]; then printf '%q ' "$@"; echo; else exec "$@"; fi; }

load() {
  DYNAMUHSIM_WS="$(robot_workspace "$REPO")" || exit 1
  export DYNAMUHSIM_WS
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
  source /opt/ros/jazzy/setup.bash
  local w
  for w in dynamuhsim_uros_agent_ws dynamuhsim_agent_ws ydlidar_ros2_ws sllidar_ros2_ws; do
    if [[ -f "$HOME/$w/install/local_setup.bash" ]]; then source "$HOME/$w/install/local_setup.bash"; fi
  done
  [[ -f "$DYNAMUHSIM_WS/install/local_setup.bash" ]] || fail "chưa build. Chạy: cd $REPO && DYNAMUHSIM_WS=$DYNAMUHSIM_WS bash setup_social.sh"
  source "$DYNAMUHSIM_WS/install/local_setup.bash"
}
idle() {
  if pgrep -f 'ros2 launch dynamuhsim_navigation' >/dev/null; then fail "đang có phiên robot khác. Ctrl+C phiên đó, hoặc: bash ~/v4.sh stop"; fi
}
name() { [[ "${1:-}" =~ ^[A-Za-z0-9_-]+$ ]] || fail "cần tên bản đồ, ví dụ e2_tang1_01 (chữ không dấu, số, _ hoặc -)"; }
have() { name "${1:-}"; [[ -f "$MAPS/$1.yaml" ]] || fail "không có $MAPS/$1.yaml. Xem: bash ~/v4.sh maps"; }
keepout() {  # Vùng cấm của KTX109 mang tên khác với bản đồ
  local f="$MAPS/${1}_keepout.yaml"
  if [[ "$1" == corridor_ktx109 ]]; then f="$MAPS/corridor_new_keepout.yaml"; fi
  if [[ -f "$f" ]]; then echo "$f"; fi
}

cmd="${1:-help}"; shift || true
case "$cmd" in
  help|-h|--help) usage ;;
  maps) for f in "$MAPS"/*.yaml; do n="$(basename "$f" .yaml)"; [[ "$n" == *keepout* || "$n" == *_rooms* ]] || echo "$n$([[ -f "$MAPS/${n}_rooms.yaml" ]] && echo '   (có phòng)')"; done ;;
  check)
    ls -l /dev/dynamuhsim_base /dev/rplidar || true
    lsusb | grep -i realsense || echo "THIẾU camera RealSense"
    ls -lh "$HOME/.dynamuhsim/models/yolo26n_fp16.engine" || true
    load; for p in micro_ros_agent sllidar_ros2 realsense2_camera dynamuhsim_navigation; do echo "$p: $(ros2 pkg prefix "$p" 2>&1)"; done
    pgrep -af 'ros2 launch|jetson_bridge.service' || echo "Không có phiên robot nào đang chạy" ;;
  stop) run bash "$REPO/stop_robot.sh" ;;
  map)
    name "${1:-}"; n="$1"; shift
    [[ ! -e "$MAPS/$n.yaml" && ! -e "$MAPS/${n}_rooms.yaml" ]] || fail "bản đồ $n đã có, chọn tên khác"
    idle; load; use_jetson_screen; mkdir -p "$MAPS"
    run ros2 launch dynamuhsim_navigation slam.launch.py odom_source:=wheel_ekf use_agent:=true use_lidar:=true \
      use_slam_scan_filter:=true external_command_owner:=false enable_motor_output:=true auto_authorize_nav:=true \
      "rooms_file:=$MAPS/${n}_rooms.yaml" rviz:=true "$@" ;;
  drive) load; run ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.5 -r cmd_vel:=/cmd_vel_teleop ;;
  mark) load; run ros2 run dynamuhsim_navigation mark_room.py ;;
  save)
    name "${1:-}"; [[ ! -e "$MAPS/$1.yaml" && ! -e "$MAPS/$1.pgm" ]] || fail "$1 đã có, không ghi đè"
    load; run ros2 run nav2_map_server map_saver_cli -f "$MAPS/$1" --fmt pgm --ros-args -p save_map_timeout:=10.0 ;;
  edit) have "${1:-}"; idle; load; use_jetson_screen; run ros2 launch dynamuhsim_navigation room_edit.launch.py "map:=$MAPS/$1.yaml" ;;
  demo|nav)
    have "${1:-}"; n="$1"; shift; idle
    args=("map:=$MAPS/$n.yaml" drive_mode:=mecanum social_mode:=mppi)
    if [[ -f "$MAPS/${n}_rooms.yaml" ]]; then args+=("rooms_file:=$MAPS/${n}_rooms.yaml"); fi
    k="$(keepout "$n")"; if [[ -n "$k" ]]; then args+=("keepout_mask:=$k"); fi
    if [[ "$cmd" == nav ]]; then args=(--navigate "${args[@]}"); fi
    run bash "$REPO/start_social_demo.sh" "${args[@]}" "$@" ;;
  room) load; run ros2 run dynamuhsim_navigation navigate_to_room.py "${1:---list}" ;;
  web)
    have "${1:-}"; n="$1"; shift; idle; args=("$MAPS/$n.yaml")
    k="$(keepout "$n")"; if [[ -n "$k" ]]; then args+=("$k"); fi
    run bash "$REPO/start_web_nav.sh" "${args[@]}" "$@" ;;
  bridge)
    mode="${1:-readonly}"; [[ "$mode" =~ ^(readonly|manual|control)$ ]] || fail "MODE là readonly, manual hoặc control"
    load; run bash "$(website_checkout "$REPO")/pbl6-web-bridge/jetson_bridge/start.sh" "--$mode" ;;
  ai)
    load
    timeout 8 ros2 topic echo --once --full-length --field data /social/tracks | /usr/bin/python3 -c '
import json, sys
text = sys.stdin.read().strip().removesuffix("---").strip()
if not text: sys.exit("Không có dự báo nào. AI chưa chạy.")
s = json.loads(text)
extra = s.get("sensors", {}).get("fused", {}).get("lidar_walkers", 0)
print("ĐANG CHẠY: mode={} source={} profile={} planning={} dự báo +{} s | người chỉ LiDAR thấy: {}".format(
    s.get("mode"), s.get("source"), s.get("social_profile"), s.get("social_planning"), s.get("horizon_s"), extra))' || true
    timeout 8 ros2 topic hz /perception/human_detections || true; timeout 8 ros2 topic hz /social/grid || true
    echo "Quyết định của AI, chỉ có khi robot đang chạy tới đích. Ctrl+C để thoát."
    run ros2 topic echo /social/decision ;;
  *) usage; exit 2 ;;
esac
