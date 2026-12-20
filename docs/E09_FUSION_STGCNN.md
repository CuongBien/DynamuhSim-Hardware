# E09 Fusion LiDAR + Depth + Social-STGCNN cho Nav2 MPPI

Phương án ưu tiên 4 trong báo cáo AI: **Fusion + Social-STGCNN**. Hai nhánh tách
từ `feat/e09-dynamic-perception` tại `41a5a3e`, dùng chung toàn bộ phần dự báo và
chỉ khác mô hình chuyển động:

| Nhánh | `FollowPath.motion_model` | `vy` (MPPI → smoother → CommandOwner) | `allow_strafe` mặc định |
|---|---|---|---|
| `feat/e09-fusion-stgcnn-diff` | `DiffDrive` | khóa = 0 ở mọi tầng | `false` |
| `feat/e09-fusion-stgcnn-mecanum` | `Omni` | 0,2 m/s, ±1,5 m/s² ở MPPI **và** smoother | `true` |

**Nhánh này: `feat/e09-fusion-stgcnn-diff` (MPPI DiffDrive, khóa `vy`).**

Đường xử lý:

```text
RPLIDAR C1 /scan (10 Hz)            D435i depth/image_rect_raw (640×480, 15 FPS)
  ├ lọc điểm trúng thân robot         ├ chiếu 3D bằng CameraInfo + TF tại stamp ảnh
  ├ deskew đầu→cuối quét (đảo beam)   ├ bỏ sàn (< 9 cm) và > 1,2 m, voxel 4 cm
  └ phân đoạn nhảy khoảng cách        └ thành phần liên thông
                └──────── ghép cặp |Δt| ≤ 60 ms ────────┘
                 Hungarian cổng 0,35 m, trung bình 2 nguồn, giữ điểm chưa ghép
                                   │  (không có ảnh trong 120 ms → chỉ LiDAR)
                 Kalman + Hungarian, lịch sử 8 điểm × 0,1 s (odom)
                                   │
                 Social-STGCNN Full52 (ONNX, CPU) → 12 vị trí (1,2 s)
                                   │
                 /social/grid: 13 lớp 120×120 ô × 5 cm, frame odom
                                   │
   SocialGridCritic trong MPPI → velocity smoother → Collision Monitor → mux → CommandOwner → ESP32
```

[Node fusion](../ros2/mecanum_social_grid/scripts/fusion_node.py) không phát vận
tốc. Thuật toán LiDAR, depth và ghép là bản port của `social_mppi/perception.py`
(repo AI). Thêm cho phần cứng: lọc điểm trúng thân robot như E09
`filter_self_hits` (hộp 0,145 × 0,125 m quanh `base_footprint`), và khi camera rớt
khung thì vẫn chạy bằng LiDAR để lưới không bị gián đoạn và ID không bị reset.

## Thay đổi so với `feat/e09-dynamic-perception`

| Thành phần | Thay đổi |
|---|---|
| [dimensions.yaml](../ros2/dynamuhsim_description/config/dimensions.yaml) | Camera `z_from_floor` 0,170 → **0,210 m** (như nhánh RGB-D). LiDAR giữ 0,240 m (xem mục 5). |
| [mecanum_social_grid](../ros2/mecanum_social_grid) | Gói mới: `TimedGrid`, plugin `SocialGridCritic`, node `social_fusion`, model [stgcnn.onnx](../ros2/mecanum_social_grid/model/stgcnn.onnx), launch, RViz, test. |
| [drive.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/drive.py) | Đồng bộ trục Y của velocity smoother theo `FollowPath` (DiffDrive/Omni, `allow_strafe`). Sửa lỗi smoother xóa `vy` mà MPPI Omni đề xuất. |
| [navigation.launch.py](../ros2/dynamuhsim_navigation/launch/navigation.launch.py) | Thêm `social_mode` (`off`/`shadow`/`mppi`), `social_weight`, `social_reverse_beam_time`. Khi social bật thì mặc định mở camera. |
| [social.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/social.py) | Chỉ thêm critic vào YAML runtime khi `social_mode:=mppi`. Chấp nhận Omni và DiffDrive. |
| [nav2_mecanum.yaml](../ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml) | Khác theo nhánh (bảng trên). Các critic, giới hạn X/θ, Collision Monitor giữ nguyên. |
| [setup_social.sh](../setup_social.sh) | Tạo venv CPU, build workspace, chạy test và self-test. |

Không đổi: firmware, Collision Monitor, CommandOwner, các critic sẵn có.

## 1. Cài đặt trên Jetson

Dừng phiên navigation cũ. Trong thư mục repo (chọn **một** nhánh):

```bash
git fetch origin
git switch feat/e09-fusion-stgcnn-mecanum     # hoặc feat/e09-fusion-stgcnn-diff
git pull --ff-only
bash setup_social.sh
```

Script dùng Python 3.12 hệ thống, tạo venv `~/.local/share/dynamuhsim/stgcnn-venv`,
cài [thư viện CPU](../ros2/mecanum_social_grid/model/requirements.txt) (cần mạng
lần đầu), rồi build đến `dynamuhsim_navigation` vào `~/dynamuhsim_ros2_ws` (cùng
workspace [start_web_nav.sh](../start_web_nav.sh) nạp). Fusion đọc `/scan` và depth
thô nên **không** cần YOLO/TensorRT hay tracker E09. Chờ dòng
`Fusion Social-STGCNN self-test OK`.

Khi đổi giữa hai nhánh (hoặc các nhánh E09 khác dùng chung tên gói
`mecanum_social_grid`): dừng phiên, `git switch`, chạy lại `bash setup_social.sh`,
mở terminal mới.

Nếu thiếu công cụ:

```bash
sudo apt install python3-venv python3-colcon-common-extensions libpcl-dev \
  ros-jazzy-pcl-ros ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller
```

Kiểm tra TF sau khi build:

```bash
source ~/dynamuhsim_ros2_ws/install/setup.bash
ros2 run tf2_ros tf2_echo base_footprint camera_depth_optical_frame   # z ≈ 0.210
ros2 run tf2_ros tf2_echo base_footprint laser_frame                  # z ≈ 0.240
```

## 2. Chạy shadow khi robot đứng yên

Khóa truyền động, không cấp quyền Auto, không gửi goal. `shadow` phát lưới lên
`/shadow/grid`, MPPI **không** đọc.

**Terminal A** — chọn một cách:

- Cả stack Website (tự mở LiDAR, camera và node fusion):

  ```bash
  bash start_web_nav.sh social_mode:=shadow
  ```

- Nếu `/scan`, D435i và TF `odom → base_footprint` đã chạy, chỉ mở node fusion:

  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/dynamuhsim_ros2_ws/install/local_setup.bash
  ros2 launch mecanum_social_grid social_fusion.launch.py
  ```

**Terminal B** — cho một người đi ngang ở 1,5 / 1,6 / 1,7 m, giữ trong vùng nhìn
camera ít nhất 0,7 s mỗi lượt. Thử thêm đứng yên, đổi hướng, người bị cắt thân trên.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 run mecanum_social_grid social_check.py --mode shadow --seconds 30
```

| Kết quả | Cách đọc |
|---|---|
| `observed` | `true` khi mỗi topic có đúng một publisher, lưới có chi phí và có dự báo chuyển động. |
| `matched_lidar_depth` | Số lần một điểm LiDAR và một điểm depth được ghép. Bằng 0 khi người ở trong FOV camera → kiểm tra TF camera/LiDAR (lệch > 35 cm). |
| `frames_with_lidar_candidates`, `frames_with_depth_candidates` | Số khung mỗi cảm biến thấy ứng viên. Depth thấp khi người bị cắt thân → góc camera. |
| `degraded_frames` | `depth` tăng khi không có ảnh trong 60 ms hoặc ảnh lỗi (khung đó chạy chỉ LiDAR). Tăng liên tục → xem QoS/băng thông camera. |
| `skew_p95_ms` | Lệch thời gian LiDAR giữa quét ↔ ảnh depth, ≤ 60 ms. Với 10 Hz/15 FPS thường ≤ 35 ms. |
| `moving_frames_by_id` | Số khung có dự báo theo ID. Nhiều ID cho một người = mất người > 0,2 s hoặc nhảy vị trí. |
| `age_p95_ms`, `compute_p95_ms` | Tuổi lưới (từ stamp giữa quét/ảnh) và thời gian xử lý. Tuổi phải < 250 ms. |
| `grid_expirations`, `continuous_after_first_grid` | Mong đợi 0 và `true`. |
| `camera_height_tf_m`, `lidar_height_tf_m` | Cao độ theo TF so với `base_footprint`: ≈ 0,21 và ≈ 0,24. |
| `controller_subscribed` | `false` ở shadow, `true` ở mppi. |

RViz (cần màn hình): `/scan`, depth, lịch sử + dự báo, chi phí tại +0,6 s.

```bash
rviz2 -d "$(ros2 pkg prefix --share mecanum_social_grid)/rviz/social_fusion.rviz"
```

## 3. Ghép vào MPPI

Dừng phiên shadow bằng Ctrl+C rồi chạy:

```bash
bash start_web_nav.sh social_mode:=mppi social_weight:=6.0
```

Kiểm tra khi robot vẫn đứng yên:

```bash
ros2 param get /controller_server FollowPath.motion_model     # DiffDrive hoặc Omni theo nhánh
ros2 param get /controller_server FollowPath.critics
ros2 param get /controller_server FollowPath.SocialGridCritic.cost_weight
ros2 param get /velocity_smoother max_velocity                 # phần tử thứ 2 = vy
ros2 run mecanum_social_grid social_check.py --mode mppi --seconds 30
```

Tìm `SocialGridCritic`, trọng số 6,0 và `controller_subscribed: true`. Khi chạy
FollowPath, log `SocialGridCritic active, weighted spread` xuất hiện lần đầu có
chênh lệch chi phí giữa các rollout. `social_weight:=0.0` là lượt đối chứng (vẫn
chạy AI, không ảnh hưởng điểm). `social_mode:=off` (mặc định) quay về như cũ.

Với `navigation.launch.py` trực tiếp, thêm cùng các cờ; đối số YAML là
`nav2_params_file:=...`. Nếu dùng YAML riêng (ví dụ `nav2_w6.yaml` của repo AI),
launch vẫn tự đồng bộ trục Y smoother theo `FollowPath` của YAML đó. **Không**
dùng YAML đã có sẵn `SocialGridCritic` cùng `social_mode:=mppi` (launch sẽ báo lỗi).

## 4. Diff drive và mecanum

- **diff**: MPPI chỉ lấy mẫu `vx`, `wz`; né người bằng giảm tốc/rẽ. Smoother và
  CommandOwner khóa `vy`. Truyền `allow_strafe:=true` không làm MPPI DiffDrive
  sinh `vy`, chỉ mở strafe cho teleop qua CommandOwner nội bộ.
- **mecanum**: MPPI Omni lấy mẫu `vy` (0,2 m/s); smoother giữ nguyên `vy` thay vì
  đưa về 0. `allow_strafe:=false` khóa lại `vy` ở MPPI, smoother và CommandOwner
  mà không cần sửa YAML.
- Với `start_web_nav.sh` (`external_command_owner:=true`), bridge Website
  (`pbl6-web-bridge/jetson_bridge`, ngoài repo này) là CommandOwner. Cờ
  `allow_strafe` của launch không truyền sang bridge đó: trên nhánh mecanum, xác
  nhận bridge cho phép `linear.y`, nếu không `vy` sẽ bị chặn ở bước cuối.

### Kiểm tra vòng kín "xe không đứng yên"

Trục Y của ma trận smoother `[x, y, θ]` phải khớp mô hình MPPI. Sai lệch kinh điển:
MPPI Omni + smoother `y = 0` → MPPI đề xuất `vy`, smoother cắt về 0. Ngược lại
`allow_strafe:=false` + lệnh còn `vy ≠ 0` → CommandOwner (đã collision-check)
**dừng robot** (`Collision-checked command includes disabled strafe`). Launch đồng
bộ cả ba tầng; công cụ sau xác nhận bằng chính `controller_server`,
`velocity_smoother`, `collision_monitor` của Nav2:

```bash
source ~/dynamuhsim_ros2_ws/install/setup.bash
ros2 run mecanum_social_grid drive_check.py                       # mặc định nhánh
ros2 run mecanum_social_grid drive_check.py --allow-strafe false
ros2 run mecanum_social_grid drive_check.py --shaped --social     # use_traversability_safety, critic
```

Chạy trong ROS domain riêng (localhost), robot thật không bị ảnh hưởng, không cần
dừng stack. Gửi 4 goal: tiến 1,5 m, sang trái 1 m, chéo, sang phải 0,6 m. Đạt khi
`"ok": true`: mọi goal `SUCCEEDED`, `strafe_stops = 0`, DiffDrive giữ `vy = 0` ở mọi
tầng, Omni không bị smoother cắt `vy`. Khoảng 1 phút mỗi lần.

## 5. Giới hạn trước khi chạy thật

- **Gia tốc ngang chưa đo.** Nhánh mecanum dùng `ay_max/ay_min = ±1,5 m/s²` và
  `vy_max = 0,2 m/s` sẵn có trong MPPI. Đo gia tốc và quãng phanh ngang thật,
  chỉnh `FollowPath.vy_max/ay_max/ay_min` (smoother tự theo). Chạy lần đầu với
  `allow_strafe:=false` để so sánh.
- **CommandOwner bù vùng chết.** Đường mặc định (Collision Monitor bật) gửi lệnh
  Nav2 nguyên vẹn, không nâng. Chỉ khi `use_traversability_safety:=true`, lệnh mới
  được nâng qua vùng chết, và **chỉ theo trục trội**: `vy` trội → nâng `vy` lên
  `min_vy_active` 0,35 m/s, `vx`/`wz` giữ hướng. (Trước đây `vx` nhỏ được nâng lên
  0,08 và nhân `vy` theo cùng tỉ lệ, lệnh strafe 0,18 thành 0,72 m/s.) Lệnh thuần
  một trục (teleop, DiffDrive) không đổi.
- **LiDAR 24 cm.** Số đo mới 23 cm chưa áp dụng vì chưa xác minh mặt quét. Với
  `/scan` 2D, chênh 1 cm không đổi vị trí XY; chỉ ảnh hưởng tính toán 3D/costmap.
- **Phân cụm theo hình học** có thể bắt ghế, chân bàn, xe đẩy (vật đứng yên được
  giữ tại chỗ, không dự báo chuyển động). Kiểm tra bằng RViz và ID thực tế.
- **Đảo beam C1.** Mặc định `social_reverse_beam_time:=true` như
  `dynamic_perception.yaml`. Chỉ đổi khi đổi `inverted` của driver C1.
- MPPI horizon 1,75 s; critic chỉ chấm phần ≤ 1,2 s kể từ stamp quan sát. Chi phí
  social không thay thế costmap, Collision Monitor hay dừng khẩn.
- **Đã kiểm thử trên x86 (Jazzy)**: C++ grid test, 18 test offline (hình học
  LiDAR/depth/ghép, deskew đảo beam, lọc thân robot, ghép cặp, mất khung camera,
  toàn bộ node với TF trễ), 7 test launch, self-test, và chạy ROS graph với
  `/scan` + depth tổng hợp (150/150 khung ghép, tuổi p95 ≈ 89 ms, xử lý p95 ≈ 7 ms;
  depth mất khung vẫn 0 gián đoạn). Vòng kín `drive_check.py` với Nav2 thật:
  diff (mặc định, `allow_strafe:=true` + social) và mecanum (mặc định,
  `allow_strafe:=false`, `--shaped --social`) đều 4/4 goal, 0 lần dừng strafe.
  **Chưa** đo trên Jetson, chưa chạy C1/D435i hay động cơ thật; mô hình bánh trong
  `drive_check` là động học lý tưởng (trễ 0,1 s), không có trượt bánh mecanum.
