# Tích hợp Winding Through vào DynamuhSim-Hardware (nhánh `feat/winding`, MPPI DiffDrive)

Cập nhật 18/12/2026. Mọi phần tích hợp nằm **trong repo này**. `AI4Robotics` (nhánh `feat/winding-through`,
commit `62cee62`) chỉ là nguồn thuật toán đã port sang; robot không build hay source workspace AI4Robotics.

- Bài báo: C. Mavrogiannis et al., "Winding Through: Crowd Navigation via Topological Invariance",
  IEEE RA-L 8(1), 2023 (arXiv 2109.05084).
- Cảm nhận E09 và kết quả hành lang: [E09_AND_CORRIDOR_README.md](E09_AND_CORRIDOR_README.md).

**Trạng thái:** đã code và kiểm tra trên laptop (mục 5). **Chưa chạy trên robot.**

---

## 1. Quyết định: chạy theo DiffDrive

Bật Omni (commit `41a5a3e` + mở trục y ở `velocity_smoother`) nhưng robot vẫn chạy như xe vi sai. Nhóm chọn tích hợp
Winding với MPPI **DiffDrive**:

- `config/nav2_mecanum.yaml` trở lại bản DiffDrive đã chạy ổn trên hành lang ngày 17/12 (`vy_max 0`,
  `velocity_smoother` trục y = 0).
- Omni chuyển thành overlay `config/nav2_omni.yaml`, chỉ bật khi truyền `drive_model:=omni`. Overlay này sửa MPPI và
  `velocity_smoother` cùng lúc.
- Với DiffDrive, `WindingCritic` vẫn hoạt động: critic chấm quỹ đạo `(x, y)` của từng rollout. Robot tạo phía vượt
  bằng cách xoay rồi tiến, thay vì đi ngang.

---

## 2. Kiến trúc

```
D435i ─> E09.3 human_detector_node ─> /perception/human_detections (odom) ─┐
RPLIDAR C1 ─> /scan ─> leg_pose_tracker ─> /social/leg_tracks (vị trí + yaw) ─┤
                                                                            v
                                     human_tracker (10 Hz) ─> /social/tracks ─> cvm_predictor (5 Hz)
                                                                            └─> /social/predictions
/scan ─────────────────> human_scan_filter  ─> /scan_static                     ┐ chỉ LOCAL costmap
/camera/obstacles_cloud ─> human_cloud_filter ─> /camera/obstacles_cloud_static ┘
controller_server (MPPI DiffDrive, 20 Hz) + SocialPredictionCritic + WindingCritic
  -> velocity_smoother -> collision_monitor (/scan + RGB-D THÔ) -> cmd_mux -> CommandOwner
```

- **Một detector:** dùng YOLO26n TensorRT của E09.3. `person_detector` (YOLO Python) của AI4Robotics không được port.
- **Leg tracker đọc `/scan` thô.** `/perception/deskewed_scan` của E09.1 là **PointCloud2**, không phải LaserScan,
  nên không dùng được; bản nháp cũ ghi sai điểm này.
- **Lớp an toàn cứng giữ dữ liệu thô:** global costmap và `collision_monitor` không đổi topic.

---

## 3. Những gì đã thêm và sửa

| Vị trí | Nội dung |
|---|---|
| `ros2/dynamuhsim_perception_msgs/msg/` | Thêm `HumanTrack(Array)`, `PredictedMode`, `HumanPrediction(Array)` (port từ `social_nav_msgs`) |
| `ros2/dynamuhsim_social_critic/` (mới, C++) | `SocialPredictionCritic`, `WindingCritic` + 2 gtest, port từ `social_mppi_critic`; chỉ đổi namespace và message |
| `ros2/dynamuhsim_social/` (mới, Python) | `human_tracker` đọc thẳng detection E09 (`e09_input.py`: lọc + bù tâm thân 0.12 m); `leg_pose_tracker`, `human_scan_filter`, `map_filter`, `tracking` port nguyên; `cvm_predictor` (CVM thuần numpy, lọc dự báo xuyên tường theo `/map`); `human_cloud_filter` (mới); `config/social.yaml`; `launch/social.launch.py`; test |
| `ros2/dynamuhsim_navigation/dynamuhsim_control/nav2_profile.py` (mới) | Dựng params Nav2 lúc chạy: overlay depth, traversability, omni, social; `critics` và topic local costmap theo `social_mode` |
| `ros2/dynamuhsim_navigation/launch/navigation.launch.py` | Arg `drive_model` (`diff`, mặc định / `omni`), `social_mode` (`off`, mặc định / `social` / `winding_paper` / `winding`), `social_log_dir`. Khác `off` thì include `social.launch.py` |
| `ros2/dynamuhsim_navigation/config/` | `nav2_mecanum.yaml` về DiffDrive; mới `nav2_omni.yaml`, `nav2_social.yaml` |
| `start_winding_nav.sh` (mới) | Terminal 1 như README E09 + `social_mode`; `RVIZ=true` mở `rviz/winding_demo.rviz` |
| `stop_robot.sh` | Dừng thêm các node của `dynamuhsim_social` |

Với `social_mode:=off` và `drive_model:=diff` (mặc định), params Nav2 sinh ra giống hệt trước đây; có test khóa điều
này. Vì vậy SLAM, teleop, Nav2 nội bộ, E09 và web không đổi hành vi.

Tham số critic trong `nav2_social.yaml` đã co theo robot (khung 0.255 x 0.22 m, horizon 1.75 s, `vx_max 0.28`):

- `SocialPredictionCritic.collision_distance: 0.45`
- `WindingCritic.lambda_ref: 0.10` (AI4Robotics dùng 0.25 cho horizon 2.8 s, `vx 0.5`)
- `stride: 4`

---

## 4. Cách chạy

**Terminal 1:** robot + Nav2 + chuỗi người.

```bash
cd ~/DynamuhSim-Hardware && ./start_winding_nav.sh winding social_log_dir:=$HOME/runs/R4_head_on_01
```

**Terminal 2:** E09 perception (bắt buộc, là nguồn `/perception/human_detections`).

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch dynamuhsim_perception dynamic_perception.launch.py rviz:=true
```

**Build trên Jetson** (lần đầu; `dynamuhsim_social_critic` phải build trên chính Jetson vì plugin phụ thuộc ABI của
`nav2_mppi_controller`):

```bash
cd ~/dynamuhsim_ros2_ws
colcon build --packages-select dynamuhsim_perception_msgs dynamuhsim_social_critic dynamuhsim_social dynamuhsim_navigation
colcon test --packages-select dynamuhsim_social_critic dynamuhsim_social && colcon test-result --verbose
```

**Debug:**

- RViz (`Fixed Frame: odom`): `/social/track_markers`, `/social/prediction_markers`, `/social/leg_markers`.
- Log ý định của Winding: chạy `ros2 service call /controller_server/set_logger_levels ...` ở mức DEBUG, rồi tìm dòng
  `winding id=`.

---

## 5. Đã kiểm tra trên laptop (ROS 2 Jazzy, `nav2_mppi_controller` 1.3.14)

- `colcon build` qua: `dynamuhsim_perception_msgs`, `dynamuhsim_social_critic`, `dynamuhsim_social`.
- `colcon test dynamuhsim_social_critic`: 17 gtest qua.
- `pytest dynamuhsim_social`: 30 test qua.
- `pytest dynamuhsim_navigation/tests`: 72 test qua, 2 bỏ qua. Bộ này gồm `test_nav2_profile.py` mới.
- `dynamuhsim_navigation` **không build được trên laptop** vì máy thiếu `pcl_ros` (thiếu sẵn từ trước). Thay vào đó
  đã gọi thẳng `_nav2_bringup_setup` của launch với `LaunchContext` thật:
  - `off`: không thêm critic, local costmap đọc `/scan`.
  - `winding`: thêm 2 critic, local costmap đọc `/scan_static`, include `social.launch.py` với `use_cloud_filter=true`.
- **Smoke chuỗi người:** `social.launch.py` nhận detection E09 giả (người đi +x 1 m/s). Kết quả: `/social/tracks` có
  vận tốc 1.00 m/s ở frame `odom`; `/social/predictions` phát CVM 12 bước x 0.4 s, mỗi bước 0.4 m.
- **Nạp plugin vào Nav2 thật:** `controller_server` (params sinh với `social_mode:=winding`) configure thành công và log
  `Critic loaded : mppi::critics::SocialPredictionCritic` và `... ::WindingCritic` với `lambda_ref=0.10`.

**Chưa kiểm tra:** chạy trên robot thật, tần số MPPI trên Orin Nano, `leg_pose_tracker` với scan C1 thật, hiệu quả tránh
người.

---

## 5b. Demo "micro-cue": xem critic đoán người sắp đi đâu

`WindingCritic` phát thêm ba đầu ra (chỉ để quan sát, **không đổi chi phí**; tắt bằng
`FollowPath.WindingCritic.publish_intent: false`):

| Topic | Kiểu | Nội dung |
|---|---|---|
| `/social/intent_decision` | `std_msgs/String`, 5 Hz | `id=1 person->LEFT robot_pass=RIGHT sigma=+1 kappa=0.51 S=+0.51 (motion=… yaw=… commit=…)` |
| `/social/intent_grid` | `nav_msgs/OccupancyGrid` (odom, 6x6 m, 5 cm) | thân người 100; vùng người sắp đi tới 40 + 60·κ; quỹ đạo CVM 50 |
| `/social/intent_markers` | `MarkerArray` | mũi tên ý định của người (cam = sang trái, xanh dương = sang phải), mũi tên xanh lá = phía robot vượt, chữ `PASS RIGHT/LEFT` trên robot |

"Trái/phải" tính theo hướng đi của robot. `sigma=+1`: người sang trái, robot vượt phải.

```bash
RVIZ=true ./start_winding_nav.sh winding          # mở rviz/winding_demo.rviz
ros2 topic echo /social/intent_decision --field data
```

Cách đọc: robot phải **đang chạy** (đã có goal) thì tín hiệu chuyển động mới có (`min_rel_speed 0.15`).
Bắt đầu với người cách khoảng 3 m (`active_radius 4.0`).

**Độ nhạy với cú nhích 5 cm** (đo ngày 18/12 trên laptop):

- gtest `test_intent_grid`: CVM người nhích 5 cm/s, robot 0.28 m/s, cách 2.5 m.
  - Robot chọn đúng phía ngược lại, kappa > 0.5, và rollout DiffDrive rẽ về phía đó rẻ hơn.
  - Chỉ xoay thân 10° (yaw từ leg tracker) cũng chọn đúng phía.
  - Nhiễu ngược 2 cm/s không làm đổi phía.
- Mô phỏng tracker + CVM thật, 40–60 lượt mỗi ô, nhích 5 cm trong 1 s:

  | Nhiễu ngang E09 | Trễ nhận ra (trung vị / p90) | `|S|` khi người đứng yên, p95 | `S` sau khi nhích, p5 / p50 |
  |---|---|---|---|
  | 1 cm | 0.40 / 0.62 s | – | – |
  | 2 cm | 0.40 / 0.80 s | 0.54 | 0.30 / 0.72 |
  | 4 cm | – | 1.11 | −0.05 / 0.73 |

  Từ 2 cm nhiễu trở lên, nhiễu và cú nhích 5 cm **chồng lên nhau**: critic có thể chọn trước một phía do nhiễu.
  Trễ trên đổi phía (0.45) giúp cú nhích thật thường vẫn lật lại được, nhưng κ thấp.
- Smoke end-to-end: `controller_server` thật, `social.launch.py`, E09 giả (nhiễu 1 cm), odom giả 0.28 m/s,
  gửi `FollowPath`. Nhích trái kết thúc ở `robot_pass=RIGHT`, nhích phải ở `robot_pass=LEFT`. Nhưng trước cú nhích
  đã có lúc chọn phía theo nhiễu, và κ chỉ khoảng 0.15–0.5.

**Gợi ý để demo rõ ràng:**

1. Đo nhiễu ngang thật của E09: người đứng yên cách 3 m, xem `/social/tracks`.
2. Cú nhích nên kèm xoay thân rõ (leg tracker cho yaw), hoặc nhích 10–15 cm.
3. Cho robot chạy trước rồi người mới ra hiệu.

## 6. Việc tiếp theo trên robot

1. Build trên Jetson (mục 4). Chạy `./start_winding_nav.sh off` cùng goal #1–#3 của README E09 để xác nhận R0 không
   đổi so với ngày 17/12.
2. Robot đứng yên, `social_mode:=winding`, có người đi trước camera:
   - `/social/tracks` có id ổn định; người đứng yên vẫn đứng yên khi robot xoay tại chỗ.
   - Có `has_yaw` khi người quay mặt về robot.
   - `controller_server` vẫn giữ 20 Hz.
3. Thí nghiệm trên đoạn hành lang thẳng của `school_corridor_v2`, mỗi ô ít nhất 5 lượt, ghi `social_log_dir` và bag
   `/scan /perception/* /social/* /odometry/filtered /cmd_vel_smoothed /cmd_vel_nav_checked /dynamuhsim/cmd_vel`.

   | Mã | `social_mode` |
   |---|---|
   | R0 | `off` |
   | R2 | `social` |
   | R3 | `winding_paper` |
   | R4 | `winding` |

   Kịch bản: 1 người đối đầu; người đối đầu rồi nhích sang bên; "điệu nhảy" đối đầu; 2 người đi cạnh nhau.

   Chỉ số:
   - `min_dist`
   - % thời gian trong vùng thân mật
   - thời gian tới đích
   - thời gian khựng
   - số lần `wz` đổi dấu (|wz| > 0.15) khi người phía trước cách dưới 3 m. Với DiffDrive, robot "lắc" bằng cách xoay
     qua lại.
4. Hiệu chỉnh `lambda_ref` theo log `winding id=`. Nếu robot ép sát mép keepout, giảm `progress_weight` trước.

## 7. Rủi ro

- **Robot chậm hơn người** (0.28 so với khoảng 1.2 m/s). Lợi ích kỳ vọng là chọn phía sớm và không lắc, không phải né
  nhanh. Người đổi phía đột ngột ở gần thì chỉ còn `collision_monitor` trên dữ liệu thô.
- **DiffDrive phải xoay trước khi né.** Phía vượt cần được chọn sớm (`active_radius 4.0`).
- **Odom hỏng** (encoder RL, IMU rớt I2C; README E09 mục 2.1) làm track và cam kết `lambda_past` sai. Loại các lượt đó
  khỏi thống kê.
- **Port lệch với nguồn.** Mỗi tệp port ghi `AI4Robotics@62cee62:<đường dẫn>` ở đầu tệp; khi đồng bộ, so theo commit đó.
