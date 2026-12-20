#!/usr/bin/env bash
# Standalone project demo: ROS/Nav2 + Social-STGCNN + RViz, without Website.
set -eo pipefail

usage() {
  cat <<'USAGE'
Demo Social-STGCNN độc lập Website / Jetson Web bridge.

  bash start_social_demo.sh                     Camera thật, robot đứng yên
  bash start_social_demo.sh --navigate          Nav2 + AI, nhận goal trong RViz
  bash start_social_demo.sh --synthetic         XY tổng hợp -> ONNX thật, không driver/motor

Options:
  drive_mode:=diff_drive|mecanum                Mặc định diff_drive
  map:=/path/map.yaml                          Mặc định ~/maps/corridor_ktx109.yaml
  keepout_mask:=/path/mask.yaml                 Tự chọn <map>_keepout.yaml nếu tồn tại
  social_mode:=shadow|mppi|off                  Mặc định shadow; --navigate mặc định mppi
  social_source:=yolo_rgbd|depth               YOLO + depth căn chỉnh (mặc định) hoặc hình học cũ
  social_start_yolo:=false                     Dùng node YOLO ngoài đang phát /perception/human_detections
  yolo_engine_path:=/path/model.engine          Đổi engine YOLO26n TensorRT
  social_backend:=tensorrt|cpu                  Backend STGCNN. YOLO luôn dùng TensorRT
  scenario:=crossing|turning|standing           Kịch bản --synthetic
  rviz:=true|false                             Mặc định true
  --dry-run                                   In lệnh, không source ROS/chạy node
  -h, --help                                  Hướng dẫn

Nhận thêm tham số ROS launch (vd. use_lidar:=false cho driver đang chạy ngoài).
Chỉ --navigate bật motor và cấp quyền Nav2 cục bộ; không gửi goal tự động.
Ctrl+C phiên demo trước khi chuyển mode. Dừng Website bridge/phiên robot cũ
trước khi chạy camera thật để tránh trùng driver hoặc nguồn lệnh.
USAGE
}

fail() { echo "Lỗi: $*" >&2; exit 2; }
drive_mode=diff_drive
map_yaml="$HOME/maps/corridor_ktx109.yaml"
keepout_yaml=""
keepout_explicit=false
social_mode=""
social_source=""
social_backend="${DYNAMUHSIM_SOCIAL_BACKEND:-tensorrt}"
scenario=crossing
rviz=true
navigate=false
synthetic=false
dry_run=false
extra_args=()
for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --navigate) navigate=true ;;
    --synthetic) synthetic=true ;;
    --dry-run) dry_run=true ;;
    drive_mode:=*) drive_mode="${arg#*:=}" ;;
    map:=*) map_yaml="${arg#*:=}" ;;
    keepout_mask:=*) keepout_yaml="${arg#*:=}"; keepout_explicit=true ;;
    social_mode:=*) social_mode="${arg#*:=}" ;;
    social_source:=*) social_source="${arg#*:=}" ;;
    social_backend:=*) social_backend="${arg#*:=}" ;;
    scenario:=*) scenario="${arg#*:=}" ;;
    rviz:=*) rviz="${arg#*:=}" ;;
    external_command_owner:=*|enable_motor_output:=*|auto_authorize_nav:=*|allow_strafe:=*|nav2_params_file:=*)
      fail "Dùng --navigate để bật motor và drive_mode để chọn truyền động; demo giữ CommandOwner và cấu hình Nav2 của dự án." ;;
    *:=*) extra_args+=("$arg") ;;
    *) fail "Không hiểu '$arg'. Xem --help." ;;
  esac
done
[[ "$drive_mode" == diff_drive || "$drive_mode" == mecanum ]] || fail "drive_mode phải là diff_drive hoặc mecanum."
[[ "$rviz" == true || "$rviz" == false ]] || fail "rviz phải là true hoặc false."
[[ "$social_backend" == tensorrt || "$social_backend" == cpu ]] || fail "social_backend phải là tensorrt hoặc cpu."
[[ "$scenario" == crossing || "$scenario" == turning || "$scenario" == standing ]] || fail "scenario phải là crossing, turning hoặc standing."

command=(ros2 launch)
if [[ "$synthetic" == true ]]; then
  [[ "$navigate" == false ]] || fail "--synthetic không dùng cùng --navigate."
  [[ -z "$social_mode" && -z "$social_source" && ${#extra_args[@]} -eq 0 ]] || fail "--synthetic chỉ dùng scenario và rviz; không nhận tham số navigation."
  command+=(mecanum_social_grid social_demo.launch.py "scenario:=$scenario" "rviz:=$rviz" "social_backend:=$social_backend")
  echo "DEMO TỔNG HỢP: tracker + ONNX thật; chỉ /demo/social/*; không camera/Nav2/motor."
else
  social_source="${social_source:-yolo_rgbd}"
  [[ "$social_source" == yolo_rgbd || "$social_source" == depth ]] || fail "social_source phải là yolo_rgbd hoặc depth."
  [[ -n "$social_mode" ]] || { if [[ "$navigate" == true ]]; then social_mode=mppi; else social_mode=shadow; fi; }
  [[ "$social_mode" == off || "$social_mode" == shadow || "$social_mode" == mppi ]] || fail "social_mode phải là off, shadow hoặc mppi."
  [[ -f "$map_yaml" ]] || fail "Không tìm thấy map: $map_yaml. Dùng map:=/đường/dẫn/map.yaml."
  if [[ "$keepout_explicit" == false && -f "${map_yaml%.yaml}_keepout.yaml" ]]; then
    keepout_yaml="${map_yaml%.yaml}_keepout.yaml"
  fi
  [[ -z "$keepout_yaml" || -f "$keepout_yaml" ]] || fail "Không tìm thấy keepout: $keepout_yaml."
  camera=true
  if [[ "$social_mode" == off ]]; then camera=false; fi
  command+=(dynamuhsim_navigation navigation.launch.py
    odom_source:=wheel_ekf use_agent:=true use_lidar:=true "use_camera:=$camera"
    use_depth_costmap:=false use_traversability_costmap:=false
    use_traversability_safety:=false traversability_strict:=false use_visual_odom:=false
    "${extra_args[@]}"
    "map:=$map_yaml" "keepout_mask:=$keepout_yaml" "drive_mode:=$drive_mode"
    "social_source:=$social_source" "social_mode:=$social_mode" "social_backend:=$social_backend" "rviz:=$rviz" external_command_owner:=false
    "enable_motor_output:=$navigate" "auto_authorize_nav:=$navigate")
  echo "DEMO | map: $map_yaml | drive: $drive_mode | social: $social_mode"
  if [[ "$social_mode" != off ]]; then echo "Nguồn dự báo: $social_source"; fi
  echo "Keepout: ${keepout_yaml:-không có mask đi kèm map}"
  if [[ "$navigate" == true ]]; then
    echo "MOTOR BẬT qua CommandOwner cục bộ. RViz: 2D Pose Estimate -> kiểm tra pose -> Nav2 Goal."
    echo "Robot có thể di chuyển khi nhận goal. Giữ vùng thử trống và nút dừng vật lý trong tầm tay."
  elif [[ "$social_mode" == off ]]; then
    echo "MOTOR TẮT. Dự báo đã tắt."
  else
    echo "MOTOR TẮT. Cho người đi ngang camera ít nhất 0,7 giây để xem dự báo đến +1,2 giây."
  fi
  if [[ "$social_mode" != off && "$rviz" == true ]]; then
    echo "RViz: xám=lịch sử | xanh=hiện tại | cam=dự báo | tím=quỹ đạo tối ưu robot."
    if [[ "$social_source" == yolo_rgbd ]]; then echo "Bật lớp YOLO + depth để xem khung người và khoảng cách."; fi
  fi
fi
if [[ "$social_mode" != off ]]; then
  echo "STGCNN backend: $social_backend (tensorrt = GPU; không tự fallback CPU)"
fi
printf 'Lệnh:'; printf ' %q' "${command[@]}"; printf '\n'
[[ "$dry_run" == false ]] || exit 0

[[ -f /opt/ros/jazzy/setup.bash ]] || fail "Cần môi trường ROS 2 Jazzy."
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
# Driver overlays are optional when their nodes come from the system/another overlay.
for workspace in dynamuhsim_uros_agent_ws dynamuhsim_agent_ws ydlidar_ros2_ws sllidar_ros2_ws; do
  if [[ -f "$HOME/$workspace/install/local_setup.bash" ]]; then
    source "$HOME/$workspace/install/local_setup.bash"
  fi
done
robot_ws="${DYNAMUHSIM_WS:-$HOME/dynamuhsim_ros2_ws}"
[[ -f "$robot_ws/install/local_setup.bash" ]] || fail "Chưa build workspace $robot_ws. Chạy bash setup_social.sh."
source "$robot_ws/install/local_setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
if [[ "$synthetic" == true || "$social_mode" != off ]]; then
  social_python="${DYNAMUHSIM_SOCIAL_VENV:-$HOME/.local/share/dynamuhsim/stgcnn-venv}/bin/python"
  [[ -x "$social_python" ]] || fail "Thiếu môi trường ONNX. Chạy bash setup_social.sh."
  social_share="$(ros2 pkg prefix --share mecanum_social_grid)" || fail "Chưa cài mecanum_social_grid. Chạy bash setup_social.sh."
  [[ -f "$social_share/launch/social_demo.launch.py" ]] || fail "Overlay cũ chưa có demo. Chạy lại bash setup_social.sh."
fi
exec "${command[@]}"
