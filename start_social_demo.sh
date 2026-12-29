#!/usr/bin/env bash
# Standalone project demo: ROS/Nav2 + Social-STGCNN + RViz, without Website.
set -eo pipefail
script_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_root/social_env.sh"

usage() {
  cat <<'USAGE'
Demo Social-STGCNN độc lập Website / Jetson Web bridge.

  bash start_social_demo.sh                     Camera thật, robot đứng yên
  bash start_social_demo.sh --navigate          Nav2 + AI, nhận goal trong RViz
  bash start_social_demo.sh --synthetic         XY tổng hợp -> ONNX thật, không driver/motor

Options:
  drive_mode:=mecanum|diff_drive                Mặc định mecanum
  map:=/path/map.yaml                          Mặc định ~/maps/corridor_ktx109.yaml
  keepout_mask:=/path/mask.yaml                 Tự chọn <map>_keepout.yaml nếu tồn tại
  keepout_mask:=                               Bỏ keepout, kể cả khi có file tự chọn
  social_mode:=shadow|mppi|off                  Mặc định shadow; --navigate mặc định mppi
  social_planning:=grid|predictive             Mặc định predictive khi dùng mppi, trừ eth. dual dùng bộ né V4,
                                              các profile còn lại dùng bộ né V3
  social_profile:=dual|full52|eth|cv8|tutr|imm  Full52 + ETH +4,8 s (mặc định), Full52 +1,2 s, ETH +4,8 s,
                                              CV8 vận tốc đều, TUTR hoặc IMM +1,2 s
  social_profile:=jmid_risk                     như jmid, MPPI xét thêm mức nguy hiểm của từng kịch bản, tự thoát mắc kẹt
  social_profile:=jmid                          mạng khuếch tán dự đoán cả nhóm người cùng lúc, 20 kịch bản, +4,8 s
  social_profile:=near_far                      Full52 để phản ứng ngay, STGCNN xa train trên THÖR-MAGNI để lên kế hoạch, +4,8 s
  social_profile:=full52_robust|tutr_robust     Full52 hoặc TUTR train thêm với nhiễu của robot, +1,2 s
  social_source:=fused|yolo_rgbd|depth         LiDAR + YOLO RGB-D (mặc định, như web), chỉ camera, hoặc hình học cũ
  social_start_yolo:=false                     Dùng node YOLO ngoài đang phát /perception/human_detections
  yolo_engine_path:=/path/model.engine          Đổi engine YOLO26n TensorRT
  social_backend:=tensorrt|cpu                  Backend STGCNN. YOLO luôn dùng TensorRT
  scenario:=crossing|turning|standing           Kịch bản --synthetic
  rviz:=true|false                             Mặc định true
  flat_floor_demo:=true|false                  Demo chậm trên sàn phẳng đã kiểm tra (mặc định false)
  use_traversability_safety:=true|false        Kiểm tra mặt sàn trước lệnh motor (mặc định true)
                                              false vẫn giữ LiDAR + depth Collision Monitor cho Nav2
  camera_height_m:=0.21                        Cao độ tâm camera từ sàn, đơn vị mét
  camera_pitch_deg:=<góc đo được>               Độ, dương khi camera cúi xuống
  --dry-run                                   In lệnh, không source ROS/chạy node
  -h, --help                                  Hướng dẫn

Nhận thêm tham số ROS launch (vd. use_lidar:=false cho driver đang chạy ngoài).
Chỉ --navigate bật motor và cấp quyền Nav2 cục bộ; không gửi goal tự động.
Ctrl+C phiên demo trước khi chuyển mode. Dừng Website bridge/phiên robot cũ
trước khi chạy camera thật để tránh trùng driver hoặc nguồn lệnh.
USAGE
}

fail() { echo "Lỗi: $*" >&2; exit 2; }
drive_mode=mecanum
map_yaml="$HOME/maps/corridor_ktx109.yaml"
keepout_yaml=""
keepout_explicit=false
social_mode=""
social_profile="$SOCIAL_DEFAULT_PROFILE"
social_planning=""
social_source=""
social_backend="${DYNAMUHSIM_SOCIAL_BACKEND:-tensorrt}"
scenario=crossing
rviz=true
flat_floor_demo=false
traversability_safety=true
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
    social_planning:=*) social_planning="${arg#*:=}" ;;
    social_profile:=*) social_profile="${arg#*:=}" ;;
    social_source:=*) social_source="${arg#*:=}" ;;
    social_backend:=*) social_backend="${arg#*:=}" ;;
    scenario:=*) scenario="${arg#*:=}" ;;
    rviz:=*) rviz="${arg#*:=}" ;;
    flat_floor_demo:=*) flat_floor_demo="${arg#*:=}" ;;
    use_traversability_safety:=*) traversability_safety="${arg#*:=}" ;;
    external_command_owner:=*|enable_motor_output:=*|auto_authorize_nav:=*|allow_strafe:=*|nav2_params_file:=*)
      fail "Dùng --navigate để bật motor và drive_mode để chọn truyền động; demo giữ CommandOwner và cấu hình Nav2 của dự án." ;;
    *:=*) extra_args+=("$arg") ;;
    *) fail "Không hiểu '$arg'. Xem --help." ;;
  esac
done
[[ "$drive_mode" == diff_drive || "$drive_mode" == mecanum ]] || fail "drive_mode phải là diff_drive hoặc mecanum."
[[ "$rviz" == true || "$rviz" == false ]] || fail "rviz phải là true hoặc false."
[[ "$flat_floor_demo" == true || "$flat_floor_demo" == false ]] || fail "flat_floor_demo phải là true hoặc false."
[[ "$traversability_safety" == true || "$traversability_safety" == false ]] || fail "use_traversability_safety phải là true hoặc false."
[[ "$social_backend" == tensorrt || "$social_backend" == cpu ]] || fail "social_backend phải là tensorrt hoặc cpu."
[[ "$scenario" == crossing || "$scenario" == turning || "$scenario" == standing ]] || fail "scenario phải là crossing, turning hoặc standing."

[[ -z "$social_planning" || "$social_planning" == grid || "$social_planning" == predictive ]] || fail "social_planning phải là grid hoặc predictive."
case "$social_profile" in
  dual|near_far|jmid|jmid_risk) history=0,7; horizon=4,8 ;;
  full52|cv8|tutr|imm|full52_robust|tutr_robust) history=0,7; horizon=1,2 ;;  # 12 điểm cách nhau 100 ms, dùng bộ né V3
  eth) history=2,8; horizon=4,8 ;;
  *) fail "social_profile phải là dual, near_far, jmid, jmid_risk, full52, eth, cv8, tutr, imm, full52_robust hoặc tutr_robust." ;;
esac
command=(ros2 launch)
if [[ "$synthetic" == true ]]; then
  [[ "$social_planning" != predictive ]] || fail "--synthetic không chạy MPPI."
  [[ "$navigate" == false ]] || fail "--synthetic không dùng cùng --navigate."
  [[ "$flat_floor_demo" == false ]] || fail "flat_floor_demo chỉ dùng với camera thật."
  [[ "$traversability_safety" == true ]] || fail "use_traversability_safety chỉ dùng với camera thật."
  [[ -z "$social_mode" && -z "$social_source" && ${#extra_args[@]} -eq 0 ]] || fail "--synthetic không nhận tham số navigation."
  command+=(mecanum_social_grid social_demo.launch.py "scenario:=$scenario" "rviz:=$rviz" "social_backend:=$social_backend")
  echo "DEMO TỔNG HỢP: tracker + ONNX thật; chỉ /demo/social/*; không camera/Nav2/motor."
else
  if [[ "$flat_floor_demo" == true && "$traversability_safety" == false ]]; then
    fail "flat_floor_demo cần use_traversability_safety:=true để giữ kiểm tra mép sàn."
  fi
  social_source="${social_source:-$SOCIAL_DEFAULT_SOURCE}"
  [[ "$social_source" == yolo_rgbd || "$social_source" == fused || "$social_source" == depth ]] || fail "social_source phải là yolo_rgbd, fused hoặc depth."
  [[ -n "$social_mode" ]] || { if [[ "$navigate" == true ]]; then social_mode=mppi; else social_mode=shadow; fi; }
  [[ "$social_mode" == off || "$social_mode" == shadow || "$social_mode" == mppi ]] || fail "social_mode phải là off, shadow hoặc mppi."
  if [[ -z "$social_planning" ]]; then
    if [[ "$social_mode" == mppi && "$social_profile" != eth ]]; then social_planning=predictive; else social_planning=grid; fi
  fi
  if [[ "$social_planning" == predictive ]]; then
    [[ "$social_mode" == mppi && "$social_profile" != eth ]] || fail "predictive cần social_mode:=mppi và mọi social_profile trừ eth."
  fi
  [[ -f "$map_yaml" ]] || fail "Không tìm thấy map: $map_yaml. Dùng map:=/đường/dẫn/map.yaml."
  if [[ "$keepout_explicit" == false && -f "${map_yaml%.yaml}_keepout.yaml" ]]; then
    keepout_yaml="${map_yaml%.yaml}_keepout.yaml"
  fi
  [[ -z "$keepout_yaml" || -f "$keepout_yaml" ]] || fail "Không tìm thấy keepout: $keepout_yaml."
  camera=true  # Depth safety remains active when social forecasting is off.
  command+=(dynamuhsim_navigation navigation.launch.py
    odom_source:=wheel_ekf use_agent:=true use_lidar:=true "use_camera:=$camera"
    use_depth_costmap:=true use_traversability_costmap:=true
    "use_traversability_safety:=$traversability_safety" traversability_strict:=true use_visual_odom:=false
    "${extra_args[@]}"
    "map:=$map_yaml" "drive_mode:=$drive_mode"
    "social_planning:=$social_planning" "social_source:=$social_source" "social_mode:=$social_mode" "social_backend:=$social_backend" "rviz:=$rviz" external_command_owner:=false
    "flat_floor_demo:=$flat_floor_demo"
    "enable_motor_output:=$navigate" "auto_authorize_nav:=$navigate")
  # ros2 launch rejects name:= with no value. Omitting the optional argument
  # uses navigation.launch.py's empty default when no keepout was selected.
  if [[ -n "$keepout_yaml" ]]; then
    command+=("keepout_mask:=$keepout_yaml")
  fi
  echo "DEMO | map: $map_yaml | drive: $drive_mode | social: $social_mode | planning: $social_planning"
  social_line "$social_mode" "$social_source" "$social_profile" "$social_planning" "${extra_args[@]}"
  clock_line
  echo "Keepout: ${keepout_yaml:-không có mask đi kèm map}"
  if [[ "$traversability_safety" == false ]]; then
    echo "Kiểm tra mặt sàn trước motor đã tắt; Nav2 vẫn qua Collision Monitor dùng LiDAR và depth."
  elif [[ "$flat_floor_demo" == true ]]; then
    echo "DEMO SÀN PHẲNG: Nav2 chạy chậm trong vùng sàn đã kiểm tra; LiDAR, depth, mép nguy hiểm và Collision Monitor vẫn bật."
  else
    echo "Bảo vệ depth + mặt sàn bật; hướng chưa quan sát hoặc cảm biến lỗi sẽ chặn chuyển động."
  fi
  if [[ "$navigate" == true ]]; then
    echo "Chế độ có bật motor qua CommandOwner khi stack sẵn sàng. RViz: 2D Pose Estimate -> kiểm tra pose -> Nav2 Goal."
    echo "Robot có thể di chuyển khi nhận goal. Giữ vùng thử trống và nút dừng vật lý trong tầm tay."
  elif [[ "$social_mode" == off ]]; then
    echo "MOTOR TẮT. Dự báo đã tắt."
  else
    echo "MOTOR TẮT. Cho người đi ngang camera ít nhất $history giây để xem dự báo đến +$horizon giây."
  fi
  if [[ "$social_mode" != off && "$rviz" == true ]]; then
    echo "RViz: xám=lịch sử | xanh=hiện tại | cam=dự báo | tím=quỹ đạo tối ưu robot."
    if [[ "$social_source" == yolo_rgbd ]]; then echo "Bật lớp YOLO + depth để xem khung người và khoảng cách."; fi
  fi
fi
command+=("social_profile:=$social_profile")
if [[ "$social_mode" != off ]]; then
  echo "STGCNN $social_profile | lịch sử $history s | dự báo +$horizon s"
  echo "STGCNN backend: $social_backend (tensorrt = GPU; không tự fallback CPU)"
fi
printf 'Lệnh:'; printf ' %q' "${command[@]}"; printf '\n'
[[ "$dry_run" == false ]] || exit 0

log_dir="${DYNAMUHSIM_LOG_DIR:-$HOME/.local/state/dynamuhsim/logs}"
mkdir -p "$log_dir"
demo_log="$log_dir/demo-$(date +%Y%m%d-%H%M%S)-$$.log"
exec > >(tee -a "$demo_log") 2>&1
echo "Demo log: $demo_log"
/usr/bin/python3 "$script_root/ros2/dynamuhsim_navigation/scripts/record_resources.py" \
    --parent "$$" --log "${demo_log%.log}.memory.jsonl" &

[[ -f /opt/ros/jazzy/setup.bash ]] || fail "Cần môi trường ROS 2 Jazzy."
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/jazzy/setup.bash
# Driver overlays are optional when their nodes come from the system/another overlay.
for workspace in dynamuhsim_uros_agent_ws dynamuhsim_agent_ws ydlidar_ros2_ws sllidar_ros2_ws; do
  if [[ -f "$HOME/$workspace/install/local_setup.bash" ]]; then
    source "$HOME/$workspace/install/local_setup.bash"
  fi
done
robot_ws="$(robot_workspace "$script_root")" || exit 2
[[ -f "$robot_ws/install/local_setup.bash" ]] || fail "Chưa build workspace $robot_ws. Chạy bash setup_social.sh."
source "$robot_ws/install/local_setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
if [[ "$rviz" == true ]]; then use_jetson_screen; fi
if [[ "$synthetic" == true || "$social_mode" != off ]]; then
  social_python="${DYNAMUHSIM_SOCIAL_VENV:-$HOME/.local/share/dynamuhsim/stgcnn-venv}/bin/python"
  [[ -x "$social_python" ]] || fail "Thiếu môi trường ONNX. Chạy bash setup_social.sh."
  social_share="$(ros2 pkg prefix --share mecanum_social_grid)" || fail "Chưa cài mecanum_social_grid. Chạy bash setup_social.sh."
  [[ -f "$social_share/launch/social_demo.launch.py" ]] || fail "Overlay cũ chưa có demo. Chạy lại bash setup_social.sh."
  [[ "$social_planning" != predictive || -f "$social_share/msg/SocialDecision.msg" ]] || fail "Workspace $robot_ws chưa có V3. Chạy lại bash setup_social.sh."
  [[ ! "$social_profile" =~ ^(dual|eth)$ || -s "$social_share/model/stgcnn_eth.onnx" ]] || fail "Workspace $robot_ws chưa có ETH. Chạy lại bash setup_social.sh."
  [[ "$social_profile" != jmid* || -s "$social_share/model/jmid.onnx" ]] || fail "Workspace $robot_ws chưa có jmid. Chạy lại bash setup_social.sh."
  [[ "$social_profile" != near_far || -s "$social_share/model/stgcnn_far.onnx" ]] || fail "Workspace $robot_ws chưa có near_far. Chạy lại bash setup_social.sh."
  [[ "$social_profile" != tutr || -s "$social_share/model/tutr.onnx" ]] || fail "Workspace $robot_ws chưa có TUTR. Chạy lại bash setup_social.sh."
  [[ "$social_profile" != full52_robust || -s "$social_share/model/stgcnn_robust.onnx" ]] || fail "Workspace $robot_ws chưa có full52_robust. Chạy lại bash setup_social.sh."
  [[ "$social_profile" != tutr_robust || -s "$social_share/model/tutr_robust.onnx" ]] || fail "Workspace $robot_ws chưa có tutr_robust. Chạy lại bash setup_social.sh."
  [[ "$social_profile" != imm || -s "$social_share/config/imm.yaml" ]] || fail "Workspace $robot_ws chưa có IMM. Chạy lại bash setup_social.sh."
fi
native_args=(--workspace "$robot_ws" --backend "$social_backend")
if [[ "$synthetic" == true ]]; then native_args+=(--synthetic); fi
if [[ "$social_mode" == off ]]; then native_args+=(--no-social); fi
if [[ "$social_source" == depth ]]; then native_args+=(--geometry); fi
/usr/bin/python3 "$script_root/ros2/dynamuhsim_navigation/scripts/check_native_runtime.py" "${native_args[@]}"
exec "${command[@]}"
