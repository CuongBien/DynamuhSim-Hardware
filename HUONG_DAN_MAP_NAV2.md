# Jetson Orin Nano · Quét bản đồ, lưu số phòng, chạy Nav2 và gửi ảnh OCR

Dùng ROS 2 Jazzy trên Jetson đã chạy được E09. Lái bằng bàn phím, chọn đích bằng số phòng hoặc RViz. Website chỉ nhận ảnh và chạy OCR. Dừng Website bridge, phiên ROS cũ và teleop cũ trước khi bắt đầu. Giữ nút dừng khẩn cấp trong tầm tay.

| Thiết bị | Nhiệm vụ |
|---|---|
| ESP32-S3, RPLIDAR C1 | Điều khiển bánh xe, odometry và quét bản đồ |
| D435i | Depth, YOLO, Social-STGCNN và kiểm tra mặt sàn theo E09 |
| USB `Wed Camera: Wed Camera` | Chụp biển phòng khi Nav2 báo `SUCCEEDED`. Có thể cắm sau khi mở Nav2 |

## 1. Clone và build trên Jetson

Mở terminal mới. Dùng thư mục và workspace riêng để tránh lấy nhầm bản build cũ. Giữ nguyên thư mục mã sau khi build.

```bash
cd "$HOME"
git clone --single-branch -b codex/e09-depth-stgcnn-mppi-roomnum \
  https://github.com/CuongBien/DynamuhSim-Hardware.git DynamuhSim-Rooms
cd ~/DynamuhSim-Rooms
export DYNAMUHSIM_WS="$HOME/dynamuhsim_rooms_ws"
bash setup_social.sh
```

Chờ `Social-STGCNN self-test OK` và dòng `Ready`. Dùng JetPack, CUDA, TensorRT và các driver E09 sẵn có. Không cần nạp lại ESP32. Nếu thiếu gói ROS hoặc OpenCV, cài các gói còn thiếu rồi build lại.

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
ros2 pkg executables dynamuhsim_navigation | grep -E 'room|snapshot'
ls -1 "$M"* 2>/dev/null
```

Phải thấy hai cổng, bốn package, bốn lệnh phòng/ảnh và đúng `dynamuhsim_rooms_ws` cho navigation. Nếu đã có file cùng tên, đổi `M` ở cả ba terminal trước khi quét. Khi chạy lại Nav2 trên bản đồ cũ, giữ `M` và chuyển tới mục 5.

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

1. Ở T2, đưa robot tới điểm dừng trước cửa. Xoay robot để webcam hướng vào biển số, chừa khoảng trống quanh robot rồi bấm `k`.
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

Trong RViz chọn **Interact**, kéo đĩa xanh tới vùng sàn trống, xoay vòng để chỉnh hướng nhìn biển. Thả chuột để lưu. Ctrl+C đóng phiên này trước khi chạy Nav2.

Nếu có cầu thang hoặc mép sàn, kiểm tra [hướng dẫn vùng cấm](ros2/dynamuhsim_navigation/README.md) trên đúng bản đồ vừa lưu. Script Nav2 tự nạp `<tên_map>_keepout.yaml` nếu có.

## 5. Cấu hình nhận ảnh trên PC và token trên Jetson

**PC web** dùng nhánh [feat/roomid-ocr](https://github.com/nguyenhieu126/DynamuhSim-Website/tree/feat/roomid-ocr). Làm theo [cài đặt OCR trên server](https://github.com/nguyenhieu126/DynamuhSim-Website/blob/feat/roomid-ocr/docs/room-recognition.md). Kiểm tra DB đã có bảng `room_captures` và thư mục `models/room_ocr/` có DBNet, TrOCR. Trên PC cấu hình `.env` với IP thật, token riêng ít nhất 32 ký tự và chỉ cho Jetson truy cập cổng nhận ảnh.

```dotenv
BACKEND_BIND_HOST=192.168.1.10
PBL6_ROOM_CAPTURE_TRUSTED_NETWORKS=192.168.1.20/32
PBL6_ROOM_CAPTURE_TOKEN=<token_chung_voi_Jetson>
PBL6_BACKEND_INSTALL_OCR=true
```

Với Docker, chạy `./run.sh --build` trong repo Website trên PC. Dùng giao diện LIVE để xem ảnh thật. Chỉ dùng HTTP trên LAN riêng tin cậy. Dùng HTTPS khi đi qua mạng khác.

**Jetson, T1** nhập cùng token, không dán token vào lệnh launch. Bỏ qua nếu file đã đúng. Không cài OCR trên Jetson.

```bash
mkdir -p ~/.dynamuhsim
read -rsp "Token nhận ảnh trên PC: " TOKEN; echo
if [ "$(printf %s "$TOKEN" | wc -c)" -ge 32 ]; then
  (umask 077; printf '%s\n' "$TOKEN" > ~/.dynamuhsim/room_capture.token)
  chmod 600 ~/.dynamuhsim/room_capture.token
else
  echo "Token quá ngắn, chưa lưu"
fi
unset TOKEN
```

## 6. Kiểm tra webcam khi motor tắt

**T1** thay IP mẫu bằng IP backend. Dùng cùng terminal cho mục 7. Ví dụ chọn Mecanum. Nếu robot đang chạy DiffDrive, thay bằng `drive_mode:=diff_drive`. Lệnh dưới đây mở Nav2 và RViz, chưa cấp quyền motor.

```bash
URL="http://192.168.1.10:8000/api/robot/room-captures"
ARGS=("map:=$M.yaml" "rooms_file:=${M}_rooms.yaml" drive_mode:=mecanum \
      social_mode:=mppi use_goal_snapshot:=true "snapshot_upload_url:=$URL")
bash start_social_demo.sh "${ARGS[@]}"
```

Cắm webcam vào cổng USB còn trống, giữ nguyên ESP32, LiDAR và D435i. **T2** kiểm tra tên rồi theo dõi kết quả.

```bash
python3 -m dynamuhsim_control.room_camera
ros2 topic echo /goal_snapshot/events
```

Khi T2 báo `Found USB webcam`, dùng **T3** thử chụp một ảnh khi robot đứng yên.

```bash
ros2 service call /goal_snapshot_node/capture std_srvs/srv/Trigger '{}'
```

- Service trả `queued manual-…` khi nhận lệnh. Chờ T2 báo `uploaded`, rồi kiểm tra đúng góc nhìn và độ rõ của biển trên web.
- Node tìm lại tên `Wed Camera: Wed Camera` mỗi lần chụp. Nó bỏ qua camera RealSense và luồng metadata, đóng webcam ngay sau khi lấy ảnh. Số thiết bị và cổng USB có thể thay đổi.
- Nếu không thấy webcam, kiểm tra tên bằng `cat /sys/class/video4linux/video*/name`. Nếu có hai webcam trùng tên, chỉ giữ một chiếc. Hai dòng cùng tên của một webcam có thể là luồng hình và metadata.

## 7. Chạy Nav2 tới phòng

**T1** Ctrl+C đóng phiên thử, đợi các node tắt. Kiểm tra `echo "$M"` và `printf '%s\n' "${ARGS[@]}"`. Nếu mở terminal mới, chạy lại mục 2 và khai báo lại `URL`, `ARGS` ở mục 6. Không chạy đồng thời hai phiên.

```bash
if [ "${#ARGS[@]}" -gt 0 ]; then
  bash start_social_demo.sh --navigate "${ARGS[@]}"
else
  echo "Khai báo lại URL và ARGS ở mục 6"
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
5. Sau `SUCCEEDED`, giữ robot đứng yên. Node chờ 1 giây, mở `Wed Camera: Wed Camera` và gửi một JPEG. Chờ T2 báo kết quả trước khi gửi goal mới. Goal hủy hoặc thất bại không chụp ảnh.
6. Trên web mở **Nhận diện phòng** ở `/mapping-navigation` hoặc lịch sử ở `/ai-monitoring`. HTTP `202` nghĩa là ảnh đã vào hàng đợi. Kiểm tra kết quả OCR riêng trên web.
7. Kết thúc bằng cách hủy goal còn chạy, đợi robot dừng, Ctrl+C ở T1 rồi T2. Dùng dừng khẩn cấp nếu robot di chuyển ngoài dự kiến.

## Xử lý nhanh

| Triệu chứng | Việc cần làm |
|---|---|
| Mất TF hoặc không ghi được phòng | Xem `ros2 run tf2_ros tf2_echo map base_footprint`. Kiểm tra `/scan_slam` và `/odometry/filtered`. |
| Sai tên bản đồ, thiếu phòng | Đối chiếu `map` trong `_rooms.yaml` với tên YAML đã lưu. Không dùng file phòng của lượt quét khác. |
| Robot đứng yên | Kiểm tra nguồn motor, diagnostics ESP32, AMCL và `/traversability/safety_diagnostics`. Với `GROUND_UNKNOWN` kiểm tra vùng sàn D435i nhìn thấy. Không bỏ qua chặn an toàn. |
| Webcam thiếu, bận hoặc bị rút | Đóng ứng dụng đang dùng webcam, kiểm tra quyền nhóm `video`, cắm lại. Thử service khi vẫn ở đúng phòng. Node không chụp bù tự động khi cắm lại. |
| `queued`, mất mạng hoặc HTTP 503 | Kiểm tra URL, token và backend. Ảnh trong `~/.dynamuhsim/room_captures/pending/` được gửi lại với cùng mã goal. |
| HTTP 401, 403 hoặc 404 | Kiểm tra token, IP Jetson được phép và đường dẫn API. Ảnh ở `failed/`. Sau khi sửa, khởi động lại node nếu đổi token và thử service. |
| HTTP 409 hoặc OCR báo lỗi | 409 nghĩa là server đã có ảnh. Nếu OCR lỗi, kiểm tra model trên PC rồi chọn **Chạy lại** trên web. |
