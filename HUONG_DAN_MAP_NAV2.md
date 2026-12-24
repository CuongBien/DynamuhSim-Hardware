# Jetson Orin Nano · Quét bản đồ, lưu số phòng và chạy Nav2

Dùng ROS 2 Jazzy trên Jetson đã chạy được E09. Lái bằng bàn phím, chọn đích bằng số phòng hoặc RViz. Dừng Website bridge, phiên ROS cũ và teleop cũ trước khi bắt đầu. Giữ nút dừng khẩn cấp trong tầm tay.

| Thiết bị | Nhiệm vụ |
|---|---|
| ESP32-S3, RPLIDAR C1 | Điều khiển bánh xe, odometry và quét bản đồ |
| D435i | Depth, YOLO, Social-STGCNN và kiểm tra mặt sàn theo E09 |

## 1. Clone, build và nạp ESP32

Mở terminal mới. Dùng thư mục và workspace riêng để tránh lấy nhầm bản build cũ. Giữ nguyên thư mục mã sau khi build.

```bash
cd "$HOME"
git clone --single-branch -b feat/refactor-hardware \
  https://github.com/CuongBien/DynamuhSim-Hardware.git DynamuhSim-Rooms
cd ~/DynamuhSim-Rooms
export DYNAMUHSIM_WS="$HOME/dynamuhsim_rooms_ws"
bash setup_social.sh
```

Nếu đã có `~/DynamuhSim-Rooms` từ hướng dẫn cũ, thay lệnh `git clone` bằng khối sau rồi chạy tiếp từ `export`.

```bash
cd ~/DynamuhSim-Rooms
git remote set-branches --add origin feat/refactor-hardware
git fetch origin && git switch feat/refactor-hardware && git pull
```

Chờ `Social-STGCNN self-test OK` và dòng `Ready`. Dùng JetPack, CUDA, TensorRT và các driver E09 sẵn có. Nếu thiếu gói ROS hoặc OpenCV, cài các gói còn thiếu rồi build lại.

```bash
sudo apt update
sudo apt install python3-venv python3-opencv python3-colcon-common-extensions \
  libpcl-dev ros-jazzy-pcl-ros ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller \
  ros-jazzy-slam-toolbox ros-jazzy-interactive-markers ros-jazzy-teleop-twist-keyboard
```

Kiểm tra engine bằng `ls -lh ~/.dynamuhsim/models/yolo26n_fp16.engine`. Nếu thiếu, dùng đúng đường dẫn ONNX của đội trên Jetson và chạy khi robot đã dừng.

```bash
CONVERT_PYTHON=/path/venv/bin/python bash ros2/dynamuhsim_perception/scripts/build_yolo_trt_engine.sh "$HOME/yolo26_demo/yolo26n.onnx"
```

Bản FP16 được chuyển bằng NVIDIA ModelOpt AutoCast vì TensorRT 11 đã bỏ `--fp16`. Cách cài ModelOpt nằm ở đầu script. Nếu không có ModelOpt, thêm hai tham số cuối `"$HOME/.dynamuhsim/models/yolo26n_fp32.engine" fp32` rồi truyền `yolo_engine_path:=` tới file đó khi chạy.

**Nạp ESP32 trước khi chạy robot.** Nhánh này dùng 921600 baud cho ESP32 và Agent ([config.md](config.md), mục 1). ESP32 còn firmware 115200 hoặc 460800 sẽ mất IMU, encoder và lệnh lái. Bỏ qua lệnh nạp nếu ESP32 đã có bản này.

Ngắt nguồn công suất motor, rồi chạy trong `~/DynamuhSim-Rooms`. Lệnh đầu dừng mọi phiên robot, kể cả web bridge. Lần build đầu cần mạng và mất khoảng 6 phút.

```bash
bash stop_robot.sh
~/.platformio/penv/bin/pio run -e esp32s3_microros -t upload --upload-port /dev/dynamuhsim_base
bash hardware_tests/jetson_check/run_hw_check.sh --only base
```

Lệnh cuối không được có FAIL. Kết luận `INCOMPLETE` là bình thường vì chỉ đo ESP32. Nếu báo `OLD_BAUD`, ESP32 vẫn là bản cũ, hãy nạp lại. Sau khi nạp, không chạy các nhánh cũ dùng baud khác.

## 2. Chuẩn bị các terminal

Mở **T1, T2, T3** trên Jetson. Chạy khối sau trong **mỗi terminal**, kể cả khi mở lại. Thay `e2_tang1_01` bằng cùng một tên mới khi quét lượt khác.

```bash
cd ~/DynamuhSim-Rooms
export DYNAMUHSIM_WS="$HOME/dynamuhsim_rooms_ws"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
for w in dynamuhsim_uros_agent_ws dynamuhsim_agent_ws ydlidar_ros2_ws sllidar_ros2_ws; do
  if [ -f "$HOME/$w/install/local_setup.bash" ]; then
    source "$HOME/$w/install/local_setup.bash"
  fi
done
source "$DYNAMUHSIM_WS/install/local_setup.bash"
mkdir -p "$HOME/maps"
M="$HOME/maps/e2_tang1_01"
```

**T1** kiểm tra trước khi chạy.

```bash
ls -l /dev/dynamuhsim_base /dev/rplidar
for p in micro_ros_agent sllidar_ros2 realsense2_camera dynamuhsim_navigation; do ros2 pkg prefix "$p"; done
ros2 pkg executables dynamuhsim_navigation | grep room
ls -1 "$M"* 2>/dev/null
```

Phải thấy hai cổng, bốn package, ba lệnh phòng và đúng `dynamuhsim_rooms_ws` cho navigation. Nếu đã có file cùng tên, đổi `M` ở cả ba terminal trước khi quét. Khi chạy lại Nav2 trên bản đồ cũ, giữ `M` và chuyển tới mục 5.

## 3. Lái robot và đánh dấu phòng

**T1** đặt robot ở vị trí xuất phát, bật SLAM. Lệnh này cấp quyền motor. Chỉ lái trong khu vực trống có người giám sát. Cấu hình SLAM mặc định chưa bật bảo vệ mặt sàn bằng depth.

```bash
ros2 launch dynamuhsim_navigation slam.launch.py \
  odom_source:=wheel_ekf use_agent:=true use_lidar:=true use_slam_scan_filter:=true \
  external_command_owner:=false enable_motor_output:=true auto_authorize_nav:=true \
  "rooms_file:=${M}_rooms.yaml" rviz:=true
```

**T2** kiểm tra robot đứng yên, RViz có map, tia quét bám tường và chỉ có một publisher trên `/dynamuhsim/cmd_vel`. Nếu thiếu dữ liệu hoặc có hai publisher, dừng phiên và xử lý trước khi lái.

```bash
ros2 topic info /dynamuhsim/cmd_vel
ros2 topic echo /dynamuhsim/diagnostics --once --qos-reliability best_effort
ros2 topic echo /scan_slam --once --field header --qos-reliability best_effort
```

Chỉ lái khi `agent_connected=true`, `motor_enabled=true`, `time_sync=synced` và encoder sẵn sàng. **T2** chạy bàn phím ở tốc độ thử.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.12 -p turn:=0.5 -r cmd_vel:=/cmd_vel_teleop
```

- `i` tiến, `,` lùi, `j` / `l` xoay trái / phải. `k` dừng. Bấm `k` trước khi đổi terminal.
- Đi chậm, quét hết hành lang và các lối rẽ. Tránh mép sàn, cầu thang và góc khuất.

**T3** mở công cụ ghi phòng và giữ mở trong lúc lái.

```bash
ros2 run dynamuhsim_navigation mark_room.py
```

1. Ở T2, đưa robot tới điểm dừng trước cửa. Xoay robot theo hướng muốn dừng, chừa khoảng trống quanh robot rồi bấm `k`.
2. Ở T3, gõ `E2.104` và Enter. Chờ `[OK ] Marked room`. RViz hiện nhãn và mũi tên.
3. Lặp lại cho từng phòng. Nhập lại cùng tên để cập nhật vị trí và hướng. Dùng `ls` xem danh sách, `mv E2.104 E2.105` đổi tên, `del E2.105` xóa.
4. Quay lại gần điểm xuất phát, dừng hẳn và chờ bản đồ ổn định. Ở T3 gõ `ls` rồi `q`. Mỗi lần đánh dấu đã tự lưu.

## 4. Lưu và soát bản đồ

Giữ **T1** chạy SLAM. Dừng teleop bằng `k` rồi Ctrl+C ở T2. **T3** lưu map.

```bash
ros2 run nav2_map_server map_saver_cli -f "$M" --fmt pgm --ros-args -p save_map_timeout:=10.0
ls -lh "$M.yaml" "$M.pgm" "${M}_rooms.yaml"
cat "${M}_rooms.yaml"
```

Chờ `Map saved successfully`. Kiểm tra đủ ba file và số phòng, sau đó mới Ctrl+C ở T1. Giữ cả ba file trong cùng thư mục. File `_rooms.yaml` lưu `x, y, yaw` trong hệ tọa độ `map`.

**T1** mở lại bản đồ để soát các điểm sau khi SLAM khép vòng.

```bash
ros2 launch dynamuhsim_navigation room_edit.launch.py "map:=$M.yaml"
```

Trong RViz chọn **Interact**, kéo đĩa xanh tới vùng sàn trống, xoay vòng để chỉnh hướng dừng. Thả chuột để lưu. Ctrl+C đóng phiên này trước khi chạy Nav2.

Nếu có cầu thang hoặc mép sàn, kiểm tra [hướng dẫn vùng cấm](ros2/dynamuhsim_navigation/README.md) trên đúng bản đồ vừa lưu. Script Nav2 tự nạp `<tên_map>_keepout.yaml` nếu có.

## 5. Chạy Nav2 tới phòng

**T1** mở Nav2 và RViz để kiểm tra trước. Lệnh này chưa cấp quyền motor. Nếu robot đang chạy DiffDrive, thay bằng `drive_mode:=diff_drive`.

```bash
ARGS=("map:=$M.yaml" "rooms_file:=${M}_rooms.yaml" drive_mode:=mecanum social_mode:=mppi)
bash start_social_demo.sh "${ARGS[@]}"
```

Khi bản đồ và cảm biến đã đúng, Ctrl+C ở T1 và đợi các node tắt. Không chạy đồng thời hai phiên. Nếu mở terminal mới, chạy lại mục 2 và khai báo lại `ARGS`.

```bash
if [ "${#ARGS[@]}" -gt 0 ]; then
  bash start_social_demo.sh --navigate "${ARGS[@]}"
else
  echo "Khai báo lại ARGS ở đầu mục 5"
fi
```

1. Lệnh trên bật motor và giữ các lớp bảo vệ E09. Chọn **2D Pose Estimate** trong RViz, kéo mũi tên đúng vị trí và hướng thực tế. Kiểm tra laser khớp tường.
2. Kiểm tra **T3**. Chờ `bt_navigator` báo `active`, chỉ một nguồn motor, cảm biến hoạt động và danh sách phòng đúng.

```bash
ros2 lifecycle get /bt_navigator
ros2 topic info /dynamuhsim/cmd_vel
ros2 topic echo /traversability/safety_diagnostics --once
ros2 run dynamuhsim_navigation navigate_to_room.py --list
```

3. **T3** chọn một phòng gần để thử. Đổi `E2.104` thành tên đã lưu.

```bash
ros2 run dynamuhsim_navigation navigate_to_room.py E2.104
```

4. Có thể dùng **Interact** bấm đĩa phòng trong RViz hoặc dùng **Nav2 Goal**. Chỉ gửi một goal mỗi lần. Ctrl+C ở T3 yêu cầu hủy goal do CLI gửi. Với goal từ RViz, hủy trong RViz. Xác nhận robot đã dừng.
5. Kết thúc bằng cách hủy goal còn chạy, đợi robot dừng, Ctrl+C ở T1. Dùng dừng khẩn cấp nếu robot di chuyển ngoài dự kiến.

## Xử lý nhanh

| Triệu chứng | Việc cần làm |
|---|---|
| Mất TF hoặc không ghi được phòng | Xem `ros2 run tf2_ros tf2_echo map base_footprint`. Kiểm tra `/scan_slam` và `/odometry/filtered`. |
| Sai tên bản đồ, thiếu phòng | Đối chiếu `map` trong `_rooms.yaml` với tên YAML đã lưu. Không dùng file phòng của lượt quét khác. |
| Robot đứng yên | Kiểm tra nguồn motor, diagnostics ESP32, AMCL và `/traversability/safety_diagnostics`. Với `GROUND_UNKNOWN` kiểm tra vùng sàn D435i nhìn thấy. Không bỏ qua chặn an toàn. |
