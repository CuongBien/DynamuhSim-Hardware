# E09 RGB-D (YOLO26n) + TUTR cho Nav2 MPPI

Nhánh `feat/e09-mecanum-strafe-rgbd-tutr` = nhánh `feat/e09-rgbd-tutr-mppi`
(tách từ `feat/e09-dynamic-perception` tại `41a5a3e`) **+ mở khóa đi ngang mecanum**
(mục 6).
Đường xử lý:

```text
D435i (RGB + depth aligned, 640×480 @ 15 FPS)
  → human_detector_node (YOLO26n TensorRT FP16, E09.3)
  → /perception/human_detections (HumanDetectionArray, position_odom)
  → social_tutr: Kalman + Hungarian, lịch sử 8 điểm × 0,1 s
  → TUTR Full52 (ONNX, CPU) → 12 vị trí tương lai (1,2 s)
  → /social/grid: 13 lớp 120×120 ô, 5 cm/ô, frame odom
  → SocialGridCritic trong MPPI Omni → velocity smoother → Collision Monitor → mux → CommandOwner
```

[Node dự báo](../ros2/mecanum_social_grid/scripts/tutr_node.py) chỉ nhận
`class_name == "person"`, `class_id == 0`, `has_odom_pose == true`. Tọa độ đã ở
`odom` nên không áp TF lần hai. E09 không cấp ID cho detection, nên node dùng
[tracker riêng](../ros2/mecanum_social_grid/scripts/tracking.py). Node **không**
phát vận tốc.

## Thay đổi so với `feat/e09-dynamic-perception`

| Thành phần | Thay đổi |
|---|---|
| [dimensions.yaml](../ros2/dynamuhsim_description/config/dimensions.yaml) | Camera `z_from_floor` 0,170 → **0,210 m**. LiDAR giữ **0,240 m**. |
| [mecanum_social_grid](../ros2/mecanum_social_grid) | Gói mới: message `TimedGrid`, plugin `SocialGridCritic`, node TUTR, model [tutr.onnx](../ros2/mecanum_social_grid/model/NOTICE-TUTR.md), launch, RViz, test. |
| [navigation.launch.py](../ros2/dynamuhsim_navigation/launch/navigation.launch.py) | Thêm `social_mode` (`off`/`shadow`/`mppi`), `social_weight`, `social_detector`. Khi social bật: mặc định mở camera và bật align depth cho YOLO. |
| [social.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/social.py) | Chỉ thêm critic vào YAML runtime khi `social_mode:=mppi`. YAML gốc không đổi. |
| [setup_social.sh](../setup_social.sh) | Tạo venv CPU, build workspace, chạy test và self-test. |
| [nav2_mecanum.yaml](../ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml) | Trục Y của velocity smoother mở theo MPPI: ±0,2 m/s, ±1,5 m/s². |
| [mecanum.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/mecanum.py) | `allow_strafe` (mặc định `true`) đồng bộ MPPI + smoother + CommandOwner. `false` khóa ngang ở mọi tầng. |

Không đổi: giới hạn trục X và xoay, Collision Monitor, CommandOwner, firmware.

## 1. Cài đặt trên Jetson

Dừng phiên navigation cũ. Trong thư mục repo:

```bash
git fetch origin
git switch feat/e09-rgbd-tutr-mppi
git pull --ff-only
bash setup_social.sh
```

Script dùng Python 3.12 hệ thống, tạo venv `~/.local/share/dynamuhsim/social-venv`
và cài [thư viện CPU](../ros2/mecanum_social_grid/model/requirements.txt) (cần mạng
lần đầu). Sau đó build vào `~/dynamuhsim_ros2_ws` (cùng workspace mà
[start_web_nav.sh](../start_web_nav.sh) nạp), gồm cả `dynamuhsim_perception` có
TensorRT/CUDA. Chờ dòng `TUTR self-test OK`.

Nếu thiếu công cụ:

```bash
sudo apt install python3-venv python3-colcon-common-extensions libpcl-dev \
  ros-jazzy-pcl-ros ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller
```

**Engine YOLO26n.** Nếu script in `WARNING: YOLO26n TensorRT engine not found`,
build engine một lần trên chính Jetson:

```bash
bash ros2/dynamuhsim_perception/scripts/build_yolo_trt_engine.sh \
  /duong/dan/yolo26n.onnx ~/.dynamuhsim/models/yolo26n_fp16.engine
```

**Camera 21 cm.** Sau khi build, kiểm tra TF (đổi tên frame nếu header khác):

```bash
source ~/dynamuhsim_ros2_ws/install/setup.bash
ros2 run tf2_ros tf2_echo base_footprint camera_link     # z ≈ 0.210
ros2 run tf2_ros tf2_echo base_footprint laser_frame     # z ≈ 0.240
```

## 2. Chạy shadow khi robot đứng yên

Khóa truyền động, không cấp quyền Auto, không gửi goal. `shadow` phát lưới lên
`/shadow/grid`, MPPI **không** đọc.

**Terminal A** — chọn một cách:

- Chạy cả stack Website (tự mở camera, YOLO và TUTR):

  ```bash
  bash start_web_nav.sh social_mode:=shadow
  ```

- Nếu D435i và TF `odom → base_footprint` đã chạy, chỉ mở detector + TUTR:

  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/dynamuhsim_ros2_ws/install/local_setup.bash
  ros2 launch mecanum_social_grid social_rgbd.launch.py
  ```

Nếu `dynamic_perception.launch.py` đã chạy `human_detector_node`, thêm
`social_detector:=false` (với start_web_nav) hoặc `start_detector:=false` (với
social_rgbd) để không có hai detector. Node TUTR sẽ từ chối dữ liệu khi thấy hai
publisher trên `/perception/human_detections`.

**Terminal B** — cho một người đi ngang ở 1,5 / 1,6 / 1,7 m, giữ trong khung hình
ít nhất 0,7 s mỗi lượt. Thử thêm đứng yên, đổi hướng, người bị cắt thân trên.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 run mecanum_social_grid social_check.py --mode shadow --seconds 30
```

| Kết quả | Cách đọc |
|---|---|
| `observed` | `true` khi có đúng một publisher, lưới có chi phí và có dự báo chuyển động. |
| `frames_with_person` | Số khung YOLO thấy người có tọa độ odom. Thấp khi người bị cắt thân → kiểm tra góc camera. |
| `moving_frames_by_id` | Số khung có dự báo theo ID. Nhiều ID cho một người = YOLO mất người > 0,2 s hoặc nhảy vị trí. |
| `age_p95_ms`, `compute_p95_ms` | Tuổi lưới (từ stamp ảnh màu) và thời gian xử lý TUTR. Tuổi phải < 250 ms. |
| `grid_expirations`, `continuous_after_first_grid` | Mong đợi 0 và `true`. |
| `camera_height_tf_m` | Cao độ frame quang học màu so với `base_footprint`. Mong đợi ≈ 0,21. |
| `controller_subscribed` | `false` ở shadow, `true` ở mppi. |

RViz (cần màn hình): ảnh debug YOLO, marker người E09, lịch sử + dự báo TUTR,
chi phí tại +0,6 s.

```bash
rviz2 -d "$(ros2 pkg prefix --share mecanum_social_grid)/rviz/social_rgbd.rviz"
```

## 3. Ghép vào MPPI

Dừng phiên shadow bằng Ctrl+C rồi chạy:

```bash
bash start_web_nav.sh social_mode:=mppi social_weight:=6.0
```

Kiểm tra khi robot vẫn đứng yên:

```bash
ros2 param get /controller_server FollowPath.critics
ros2 param get /controller_server FollowPath.SocialGridCritic.cost_weight
ros2 run mecanum_social_grid social_check.py --mode mppi --seconds 30
```

Tìm `SocialGridCritic`, trọng số 6,0 và `controller_subscribed: true`. Khi chạy
FollowPath, log `SocialGridCritic active, weighted spread` xuất hiện lần đầu có
chênh lệch chi phí giữa các rollout. `social_weight:=0.0` là lượt đối chứng
(vẫn tải AI, không ảnh hưởng điểm). `social_mode:=off` (mặc định) quay về như cũ.

Với `navigation.launch.py` trực tiếp, thêm cùng các cờ. Lưu ý đối số YAML của
launch này là `nav2_params_file:=...`.

## 4. Khi không có dự báo

```bash
ros2 topic hz /perception/human_detections          # ~15 Hz
ros2 topic echo /perception/human_detections --once  # has_odom_pose: true
ros2 topic info -v /camera/camera/aligned_depth_to_color/image_raw
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /social/tracks --once
```

- Không có `/perception/human_detections`: xem log `human_detector_node` (engine
  thiếu/sai phiên bản TensorRT, chưa có ảnh aligned depth).
- `has_odom_pose: false`: thiếu TF camera → odom tại thời điểm ảnh.
- Log `Expected fresh detections`: tuổi detection > 250 ms (tải CPU/GPU, đồng hồ).
- Lịch sử 8 điểm cần ≥ 0,7 s quan sát liên tục; trước đó lưới giữ vị trí hiện tại.
  Mất người > 0,2 s thì tạo ID mới. Dịch chuyển < 8 cm trong 0,7 s coi là đứng yên.

## 5. Giới hạn trước khi chạy thật

- Đi ngang đã mở (mục 6). Cần thử trên robot thật theo các bước ở mục 6 trước khi
  chạy cùng người.
- MPPI horizon 1,75 s; critic chỉ chấm phần ≤ 1,2 s kể từ stamp ảnh. Phần còn lại
  do các critic sẵn có chấm.
- YOLO với camera thấp (21 cm) có thể không nhận được người bị cắt thân trên. Đo
  `frames_with_person` ở 1,5–1,7 m trước khi dựa vào chế độ này.
- Đã kiểm thử trên x86 (Jazzy): C++ grid test, 10 test offline (khớp đầu ra TUTR
  với repo AI tới 1e-4), 4 test launch, self-test, và chạy ROS graph với detection
  tổng hợp. **Chưa** đo trên Jetson, chưa chạy YOLO/TensorRT thật hay động cơ thật.
- Chi phí social không thay thế costmap, Collision Monitor hay dừng khẩn. Kiểm tra
  quy trình [Website và CommandOwner](website_ros_integration.md) trước khi cấp
  quyền điều khiển.

## 6. Đi ngang mecanum

Lệnh vận tốc đi qua các tầng sau. Trên nhánh gốc E09, chỉ **velocity smoother** chặn `vy`:

| Tầng | File | Giới hạn `vy` |
|---|---|---|
| MPPI Omni | [nav2_mecanum.yaml](../ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml) `FollowPath` | `vy_max 0.2`, `vy_std 0.12`, `ay_max/ay_min ±1.5` (giữ nguyên) |
| Velocity smoother | cùng file, `velocity_smoother` | **trước: 0 → nay: ±0,2 m/s, ±1,5 m/s²** |
| Collision Monitor | cùng file, `FootprintApproach` | Mô phỏng cả `vy` với footprint, nguồn `/scan` 360° |
| cmd_mux | [cmd_mux_node.py](../ros2/dynamuhsim_navigation/scripts/cmd_mux_node.py) | Chuyển nguyên `linear.y` |
| CommandOwner | [ros_node.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/ros_node.py) + [control_owner.yaml](../ros2/dynamuhsim_navigation/config/control_owner.yaml) | `allow_strafe true`, `max_vy 0.88`, `min_vy_active 0.35`, `vy_deadband 0.02` |
| Firmware ESP32 | [control.cpp](../microros/src/control.cpp) | Động học mecanum đủ `vx, vy, wz`, kẹp theo `maxVy` hiệu chuẩn |
| EKF | [ekf.yaml](../ros2/dynamuhsim_bringup/config/ekf.yaml) | Đã hợp nhất `vx, vy` từ odom bánh |

Launch đọc `vy_max`, `ay_max`, `ay_min` của MPPI rồi ghi vào trục Y của smoother
trong file runtime, nên chỉ cần chỉnh MPPI. Khóa lại ngay bằng:

```bash
bash start_web_nav.sh allow_strafe:=false   # MPPI vy_max=0, smoother Y=0, owner bỏ vy
```

Với `start_web_nav.sh` (`external_command_owner:=true`), CommandOwner nằm trong
bridge Website và dùng cùng `control_owner.yaml`. Cờ `allow_strafe:=false` khóa
MPPI và smoother, nên bridge Website không nhận `vy` khác 0.

### Vì sao Omni + smoother Y = 0 làm xe đứng/bò rồi hủy goal

MPPI Jazzy lấy vận tốc **đo từ odom** làm trạng thái đầu và chỉ cho đổi
`ay_max × model_dt = 1,5 × 0,05 = 0,075 m/s` mỗi chu kỳ. Khi smoother xóa `vy`,
odom luôn báo `vy = 0`, nên lệnh ngang kế tiếp lại bị giới hạn ≤ 0,075 rồi lại bị
xóa. Quỹ đạo MPPI tính (có đi ngang) không bao giờ được thực thi.

Mô phỏng vòng kín với `controller_server` MPPI + `velocity_smoother` thật của Nav2
1.3.14 và đế omni lý tưởng, đường đi trong `odom`:

| YAML | Ngang 0,8 m | Chéo (0,6; 0,6) | Thẳng 1 m |
|---|---|---|---|
| E09 cũ (Y = 0) | **ABORTED** sau 17,4 s, đi được 0,58 m | **ABORTED** sau 15,8 s | Đạt, 3,0 s |
| Nhánh này (Y = ±0,2) | Đạt, 3,2 s | Đạt, 2,3 s | Đạt, 3,0 s |
| Nhánh này + `allow_strafe:=false` | Đạt, 4,85 s (xoay rồi đi) | Đạt, 3,15 s | Đạt, 3,0 s |

Quy tắc: MPPI `Omni` thì smoother phải mở trục Y; muốn khóa ngang thì khóa **cả**
MPPI (`vy_max: 0`) lẫn smoother. Launch tự làm việc này qua `allow_strafe`.

### CommandOwner: nâng tốc kiểu mecanum

Với lệnh chưa qua Collision Monitor (bridge Website khi `nav_collision_checked`
là `false`, và lệnh tay), CommandOwner nâng lệnh quá chậm lên ngưỡng thắng ma sát
tĩnh (`min_vx_active 0.08`, `min_vy_active 0.35`). Logic cũ viết cho diff-drive: nâng
`vx` rồi nhân `vy` theo cùng hệ số, ví dụ `(0.021, 0.20)` → `vy = 0.762 m/s`, gấp
3,8 lần `vy_max` của MPPI. Bản sửa coi (vx, vy) là một vector. Nếu đã có một trục
đạt ngưỡng thì không nâng. Nếu cả hai trục dưới ngưỡng thì nhân cả lệnh (gồm `wz`)
với hệ số nhỏ nhất, vừa đủ để một trục chạm ngưỡng, nên hướng đi được giữ nguyên:
`(0.021, 0.20)` → `(0.037, 0.35)`. Lệnh chỉ đi thẳng, chỉ đi ngang hoặc quay tại chỗ
cho kết quả như cũ.

**Lưu ý `min_vy_active: 0.35`.** Đi ngang chậm vẫn được nâng lên 0,35 m/s, cao hơn
`vy_max` 0,2 của MPPI.

### Ma sát tĩnh: khi nào xe có thể đứng yên

Lệnh Nav2 đã qua Collision Monitor (`nav_collision_checked: true`, mặc định với
owner cục bộ của `navigation.launch.py`) **không** được nâng tốc. Từ trạng thái đứng
yên, MPPI chỉ tăng mỗi chu kỳ `0,075 m/s` theo `vy` và `0,2 rad/s` theo `wz`. Mô
phỏng vòng kín với ngưỡng của `control_owner.yaml` (`vx 0.08`, `vy 0.35`, `wz 0.55`):

| Mô hình bánh | Owner | Ngang 0,8 m (mecanum) | Ngang 0,8 m (diff) |
|---|---|---|---|
| Lệnh dưới ngưỡng không bao giờ quay (open-loop, không PID) | cục bộ | **đứng yên, ABORTED 12 s** | **đứng yên, ABORTED 12 s** |
| Như trên | Website (`_shape_command`) | Đạt, 2,45 s | Đạt, 4,15 s |
| PID tích phân bứt ma sát sau 0,8 s | cục bộ | Đạt, 3,8 s | Đạt, 5,6 s |

Firmware có PID vòng kín (`coulombFfPwm 55`, `ki 35`, chống bão hòa 180 PWM)
nên lệnh nhỏ giữ liên tục vẫn làm bánh quay. Xe chỉ kẹt hẳn khi firmware chạy
**open-loop**. Kiểm tra trước khi chạy tự động:

```bash
ros2 topic echo /dynamuhsim/diagnostics --once | grep -A1 calibration
# cần: verified_pid_closed_loop  (verified_open_loop = PID tắt)
```

Gia tốc MPPI (`ax ±2,5`, `az ±4,0`) cao hơn smoother (`±1,5`, `±2,0`). Lệch này
không gây đứng xe, chỉ khiến xe chậm hơn quỹ đạo MPPI tính. Giữ theo thông số đội
đã chỉnh. Muốn dự báo khớp hơn thì hạ `ax_max/ax_min/az_max` của MPPI về bằng
smoother rồi đo lại.

### Thử trên robot thật

1. Kê bánh khỏi sàn, chạy `bash start_web_nav.sh`, điều khiển tay đi ngang trái/phải
   ở 0,1 và 0,2 m/s. Kiểm tra cả 4 bánh quay đúng chiều kiểu X và
   `ros2 topic echo /wheel/odom --field twist.twist.linear.y` khác 0.
2. Đặt robot xuống khu vực trống. Đo quãng trượt khi nhả lệnh ở 0,2 m/s. Nếu
   > 5 cm, giảm `ay_max`/`ay_min` của MPPI (smoother tự theo).
3. Kiểm tra odom ngang: đi ngang 1 m bằng tay, so `/odometry/filtered` với thước.
4. Gửi goal lệch ngang 0,5 m. Theo dõi:

   ```bash
   ros2 topic echo /cmd_vel_nav --field linear.y        # MPPI
   ros2 topic echo /cmd_vel_smoothed --field linear.y   # phải khác 0
   ros2 topic echo /cmd_vel_nav_checked --field linear.y
   ```

5. Chỉ khi các bước trên ổn mới thêm `social_mode:=mppi` và cho người đi ngang.

## 7. Bộ nhớ trên Orin Nano (mục tiêu < 6 GiB)

Orin Nano có 8 GB dùng chung cho CPU và GPU. Bộ nhớ CUDA/TensorRT của YOLO26n nằm
trong RAM hệ thống nhưng **không** hiện trong RSS của tiến trình. Vì vậy cần đo
`MemTotal − MemAvailable` khi cả stack đang chạy.

Phần nhánh này thêm vào, đo trên x86 với 12 người ở 15 FPS trong 120 s:

| Thành phần | RAM |
|---|---|
| Node TUTR (`tutr_node.py`, ONNX Runtime CPU 1 luồng) | ~149 MiB, ổn định, không rò rỉ (+0,4 MiB sau 110 s) |
| Lưới social trong MPPI (`SocialGridCritic`) | 1 lưới 13×120×120 byte ≈ 0,2 MiB |
| `human_detector_node` (YOLO26n FP16) | Có sẵn từ E09; phải đo trên Jetson |

Mọi bộ đệm của node TUTR đều có giới hạn: tối đa 5 khung chờ, 12 track, 100 điểm
mỗi track. Track mất quá 0,2 s thì bị xóa.

**Đo trên Jetson** khi stack chạy giống lúc thi (người đi lại, có goal):

```bash
source ~/dynamuhsim_ros2_ws/install/setup.bash
sudo python3 "$(ros2 pkg prefix mecanum_social_grid)/lib/mecanum_social_grid/mem_check.py" \
  --seconds 120 --limit-gib 6
```

Không có `sudo` vẫn chạy được (`ros2 run mecanum_social_grid mem_check.py ...`), chỉ
là không đọc được sự kiện OOM của kernel.
`peak_used_gib` phải < 6 và `kernel_oom_events` phải rỗng; khi đó lệnh trả mã 0.
`not_in_process_rss_gib` xấp xỉ phần GPU, kernel và buffer camera.
`top_processes_peak_rss_mib` chỉ ra tiến trình tốn RAM nhất. RSS cộng theo tên nên
chương trình nhiều tiến trình có thể bị đếm trùng phần bộ nhớ chia sẻ.

**Nếu vượt 6 GiB hoặc từng bị OOM:**

- **Không build engine TensorRT khi stack đang chạy.**
  [build_yolo_trt_engine.sh](../ros2/dynamuhsim_perception/scripts/build_yolo_trt_engine.sh)
  cấp 2 GB workspace cho `trtexec`. Chạy `bash stop_robot.sh` trước khi build.
- Không mở RViz, trình duyệt hay VS Code trên Jetson khi chạy thi. Xem RViz từ máy
  khác cùng `ROS_DOMAIN_ID`. `start_web_nav.sh` đã đặt `rviz:=false`.
- Giữ `use_depth_costmap:=false` và `use_traversability_costmap:=false` như
  `start_web_nav.sh` nếu không cần, vì chúng thêm xử lý point cloud.
- Build lần đầu bằng `setup_social.sh` (đã giới hạn 1 job). Không chạy colcon song
  song khi stack đang chạy.
- Theo dõi trực tiếp: `tegrastats --interval 1000` (cột `RAM x/yMB`).
