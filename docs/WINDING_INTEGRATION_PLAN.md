# Phương án tích hợp Winding Through vào DynamuhSim-Hardware (nhánh `feat/winding`)

Ngày lập: 18/12/2026.

**Phạm vi:** mọi phần tích hợp nằm **trong repo này** (`DynamuhSim-Hardware`). `AI4Robotics` (nhánh
`feat/winding-through`, commit `62cee62`) chỉ là **nguồn thuật toán để port sang**. Robot không build, không
source workspace AI4Robotics và không cần nhánh đó khi chạy.

- Nguồn thuật toán: `AI4Robotics/ros/social_mppi_critic` (`WindingCritic`, `SocialPredictionCritic`),
  `AI4Robotics/ros/social_nav` (tracker, leg tracker, predictor, scan filter), `AI4Robotics/ros/socialpred`
  (chỉ lấy phần CVM), tài liệu `AI4Robotics/docs/HUONG_WINDING_THROUGH.md`.
- Bài báo: C. Mavrogiannis et al., "Winding Through: Crowd Navigation via Topological Invariance",
  IEEE RA-L 8(1), 2023 (arXiv 2109.05084).
- Cảm nhận E09 và kết quả hành lang: [E09_AND_CORRIDOR_README.md](E09_AND_CORRIDOR_README.md).

Tài liệu này thay thế bản nháp `AI4Robotics/docs/PHUONG_AN_E09_WINDING.md`. Bản nháp đặt code tích hợp trong
AI4Robotics và dùng hai workspace song song.

---

## 0. H0: mở trục y cho `velocity_smoother` (ĐÃ SỬA, chưa thử trên robot)

Commit `41a5a3e` đã chuyển MPPI sang `Omni` (`vy_max 0.2`, `vy_std 0.12`, `ay ±1.5`), nhưng `velocity_smoother` vẫn
để `vy = 0`. Smoother đứng sau MPPI nên cắt hết lệnh đi ngang.

Đã sửa trong `ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml`:

```yaml
velocity_smoother:
  max_velocity: [0.28, 0.20, 1.0]
  min_velocity: [-0.18, -0.20, -1.0]
  max_accel:    [1.5, 1.5, 2.0]
  max_decel:    [-1.5, -1.5, -2.0]
```

Kiểm tra trên laptop: YAML hợp lệ, `max_velocity` khớp `FollowPath.vx_max/vy_max`, `pytest ros2/dynamuhsim_navigation/tests`
cho 63 passed, 2 skipped. **Chưa chạy trên robot.**

Phạm vi ảnh hưởng: chỉ các launch nạp `nav2_mecanum.yaml`, gồm `navigation.launch.py` (Nav2 nội bộ, E09,
`start_web_nav.sh`), `first_navigation.launch.py` và `costmap_check.launch.py`. `rviz_navigation.launch.py` có
overlay smoother riêng. Quét map, teleop, lưu map và E09 Perception không bị ảnh hưởng.

**Cần làm trên robot trước khi đi tiếp:**

1. **Đo dead-zone đi ngang.** Ở `navigation.launch.py`, lệnh Nav2 đã qua collision monitor nên `CommandOwner`
   **không bù dead-zone** (`nav_collision_checked=true`). Bánh mecanum có thể cần `vy` khoảng 0.35 m/s mới trượt
   ngang được (`min_vy_active` trong `control_owner.yaml`). Cho robot chạy `vy` = 0.10 / 0.15 / 0.20 bằng Nav2 hoặc
   `/cmd_vel_teleop`, ghi lại `/odometry/filtered` và quan sát bằng mắt. **Dừng ở đây nếu 0.20 không đi ngang được.**
   Bù dead-zone cho Nav2 là một quyết định riêng, không gộp vào Winding.
2. **Chạy lại goal #1–#3** trong README E09 (map `school_corridor_v2` + keepout) để có mốc R0 mới. Các lượt chạy
   ổn định trước đây thực chất là DiffDrive.

---

## 1. Kiến trúc trong repo này

```
D435i ──> E09.3 human_detector_node ──> /perception/human_detections (odom) ─────────────┐
RPLIDAR C1 ─> /scan ─> E09.1 dynamic_perception_node ─> /perception/deskewed_scan ─┐       │
                                                                                 v       v
                                     [dynamuhsim_social] leg_pose_tracker ─> human_tracker (10 Hz)
                                                         (vị trí + yaw thân)      │ /social/tracks
                                                                                  v
                                     [dynamuhsim_social] cvm_predictor (5 Hz) ─> /social/predictions
 /scan, /camera/obstacles_cloud ─> [dynamuhsim_social] human_scan_filter, human_cloud_filter ─> local_costmap
                                                                                  │
 [dynamuhsim_social_critic] SocialPredictionCritic + WindingCritic ─> MPPI Omni (controller_server, 20 Hz)
   -> velocity_smoother -> collision_monitor (/scan THÔ + RGB-D THÔ) -> cmd_mux -> CommandOwner
```

Nguyên tắc:

1. **Một workspace (`dynamuhsim_ros2_ws`).** Plugin critic được build cùng repo robot nên `controller_server` tìm
   thấy plugin mà không cần source thêm gì.
2. **Một detector, một tracker.** Dùng YOLO26n TensorRT của E09.3 và **không port** `person_detector`
   (YOLO11n-seg Python). `human_tracker` đọc thẳng `/perception/human_detections`, nên không cần node cầu nối.
3. **Lớp an toàn cứng giữ dữ liệu thô.** `collision_monitor` vẫn đọc `/scan` và `/camera/obstacles_cloud` thô; chỉ
   local costmap dùng dữ liệu đã xóa người.
4. **Bật bằng launch arg, mặc định tắt.** `navigation.launch.py social_mode:=off` (mặc định) cho ra stack y hệt
   hiện tại, nên SLAM, teleop, E09 và web không đổi.
5. **Port tối thiểu, ghi nguồn.** Mỗi tệp port ghi ở đầu tệp: nguồn `AI4Robotics@62cee62:<đường dẫn>` và các chỗ đã
   đổi. Không port SocialVAE, MoFlow, Transmotion, conformal, ghost sim.

---

## 2. Các gói và tệp mới

### 2.1 Message: thêm vào `ros2/dynamuhsim_perception_msgs`

Không tạo gói `social_nav_msgs` riêng, để tránh trùng tên nếu sau này có ai source AI4Robotics. Thêm vào gói
message E09 sẵn có:

| Message mới | Nguồn | Ghi chú |
|---|---|---|
| `HumanTrack.msg`, `HumanTrackArray.msg` | `social_nav_msgs` | giữ đủ trường `has_yaw`, `yaw`, `yaw_std`, `source`, `time_since_camera` |
| `PredictedMode.msg`, `HumanPrediction.msg`, `HumanPredictionArray.msg` | `social_nav_msgs` | giữ `conformal_radius` (luôn phát 0) để critic không phải sửa logic |

Gói này hiện không có dependency nặng, nên thêm message không ảnh hưởng E09.

### 2.2 `ros2/dynamuhsim_social_critic` (C++, ament_cmake): plugin MPPI

- Port `social_cost.hpp`, `winding_cost.hpp` (toán thuần, không sửa), `social_prediction_critic.{hpp,cpp}`,
  `winding_critic.{hpp,cpp}`, `social_critic.xml`.
- Đổi namespace message `social_nav_msgs` thành `dynamuhsim_perception_msgs`. Plugin vẫn giữ tên
  `mppi::critics::WindingCritic` / `SocialPredictionCritic`.
- Port nguyên 2 gtest (`test_social_cost.cpp`, `test_winding_cost.cpp`). `colcon test` phải qua trước khi bật trên robot.
- Đối chiếu phiên bản `nav2_mppi_controller` trên Jetson với máy đã test ở AI4Robotics. Plugin critic phụ thuộc ABI
  của MPPI nên phải build trên Jetson.

### 2.3 `ros2/dynamuhsim_social` (Python, ament_python): chuỗi người

| Tệp port | Thay đổi so với nguồn |
|---|---|
| `tracking.py`, `geom.py`, `ros_utils.py` | giữ nguyên |
| `human_tracker.py` | đầu vào camera đổi thành `/perception/human_detections` (`dynamuhsim_perception_msgs/HumanDetectionArray`): dùng `position_odom` khi `has_odom_pose`; lọc `valid_depth_samples >= 12`, `depth_m` trong [0.4, 6.0], `z` trong [0.2, 2.0]; bù tâm thân `torso_center_offset 0.12 m` dọc tia camera->người (có cờ bật/tắt, port hàm cần dùng từ `depth_utils.py`) |
| `leg_pose.py`, `leg_pose_tracker.py` | `scan_topic` mặc định `/perception/deskewed_scan`; `lidar_profile: rplidar_c1`; `lidar_height` theo URDF |
| `trajectory_predictor.py` thành `cvm_predictor.py` | chỉ CVM: port `socialpred/{base,cvm,geometry}.py` (numpy thuần) và `map_filter.py`; bỏ backend học sâu và conformal |
| `human_scan_filter.py` | giữ nguyên |
| `human_cloud_filter.py` (MỚI) | xóa điểm `/camera/obstacles_cloud` trong bán kính 0.35 m quanh mỗi track (theo cột đứng), xuất `/camera/obstacles_cloud_static` |
| `config/social.yaml` | gộp `common.yaml` + `huong_cvm.yaml`, đặt `base_frame: base_footprint`, `target_frame: odom` |
| `launch/social.launch.py` | chạy 5 node trên, arg `use_leg_tracker` (mặc định true), `log_dir` |
| `test/` | port `test_tracking_geom.py`, `test_leg_pose.py`, `test_map_filter.py`; thêm test chuyển đổi message E09 |

Bỏ qua khi port: `person_detector.py`, `pose_depth.py`, `ghost_humans.py`, `leg_sim.py`, `prediction_to_cloud.py`. Có
thể port `ghost_humans.py` ở giai đoạn 2 nếu muốn chạy kịch bản người ảo trên robot thật.

### 2.4 Thay đổi trong `ros2/dynamuhsim_navigation`

| Mã | Tệp | Nội dung |
|---|---|---|
| H1 | `launch/navigation.launch.py` | arg `social_mode:=off\|social\|winding_paper\|winding` (mặc định `off`). Khác `off` thì gộp `config/nav2_social.yaml` **sau** `depth_voxel_costmap.yaml` và `traversability_costmap.yaml`, chỉnh `WindingCritic.enabled`/`side_weight` theo mode, và include `dynamuhsim_social/launch/social.launch.py` |
| H2 | `config/nav2_social.yaml` | overlay xã hội riêng cho robot (mục 3) |
| H3 | `tests/test_social_overlay.py` | test: `social_mode:=off` cho config y hệt hiện tại; mode khác thì `critics` có đủ 10 critic, topic local costmap đổi sang bản `_static`, `collision_monitor` và global costmap giữ topic thô, motion model và giới hạn vận tốc không đổi |
| H4 | `start_winding_nav.sh` (mới) | gói lệnh ở mục 5 |

`slam.launch.py`, `control_owner.yaml`, `ros_node.py`, firmware và các `start_web_*.sh` **không sửa**.

---

## 3. Overlay `config/nav2_social.yaml`

Overlay chung của AI4Robotics (`vx 0.5`, `vy 0.4`, `time_steps 56`, `batch 1000`, `robot_radius 0.175`) **không dùng**.
Overlay của robot chỉ thêm critic và đổi topic:

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic",
                "SocialPredictionCritic", "WindingCritic"]   # list bị THAY khi gộp: phải đủ 10
      SocialPredictionCritic:
        topic: /social/predictions
        use_conformal: false
        collision_distance: 0.45     # 0.168 (bán kính bao footprint 0.255x0.22) + 0.25 người + ~0.03
        # các tham số khác lấy theo AI4Robotics nav2_social_overlay.yaml
      WindingCritic:
        topic: /social/predictions
        track_topic: /social/tracks
        lambda_ref: 0.10             # xem ghi chú
        stride: 4                    # 35 bước -> 9 điểm góc
        active_radius: 4.0
        min_clearance: 0.45
        cost_weight: 1.0
        side_weight: 4.0             # social_mode:=winding_paper đặt 0 (đúng bài báo)
local_costmap:
  local_costmap:
    ros__parameters:
      obstacle_layer:
        scan:        {topic: /scan_static}                     # local obstacle_layer chỉ có nguồn scan
      voxel_layer:
        depth_mark:  {topic: /camera/obstacles_cloud_static}   # depth của local nằm ở voxel_layer
# global_costmap (obstacle_layer: scan + depth_mark + depth_clear) KHÔNG đổi: giữ dữ liệu thô.
```

Không đặt `motion_model`, `vx_max`, `vy_max`, `time_steps`, `batch_size`, `footprint`, `inflation`. Các giá trị này giữ
theo `nav2_mecanum.yaml`.

**Ghi chú `lambda_ref`:** AI4Robotics chỉnh tham số cho horizon 2.8 s với `vx 0.5`/`vy 0.4`, tức robot tiến 1.4 m và
ngang 1.12 m trong một horizon. Robot này có horizon 1.75 s với `vx 0.28`/`vy 0.20`, tức tiến 0.49 m và ngang 0.35 m,
khoảng 31–35 %. Co tuyến tính thì `0.25 x 0.31 ≈ 0.08`. Bắt đầu với 0.10, rồi hiệu chỉnh bằng log DEBUG
(`winding id=`) trên một lượt đối đầu: nếu chênh lệch `lambda` giữa các rollout nhỏ hơn 0.02 vòng thì critic gần như
không phân biệt được rollout. Trước khi lên robot, chạy `AI4Robotics/scripts/sim_winding_mppi.py` với giới hạn của
robot (chỉ để chọn tham số, không phải code tích hợp).

---

## 4. Thứ tự làm và tiêu chí xong

| Bước | Việc | Xong khi |
|---|---|---|
| 1 | H0 (đã sửa), đo dead-zone `vy`, R0 mới | robot đi ngang được với `vy` ≤ 0.20; goal #1–#3 thành công |
| 2 | 2.1 message + 2.2 critic | `colcon build/test` qua trên Jetson; `social_mode:=off` không đổi hành vi |
| 3 | 2.3 chuỗi người (robot đứng yên, `social_mode:=off`, chạy `social.launch.py` riêng) | trong RViz (`Fixed Frame: odom`), người đứng yên vẫn đứng yên khi robot xoay tại chỗ; mỗi người một id; có `has_yaw` khi người quay mặt về robot |
| 4 | H1–H3: bật overlay + critic | log `Critic loaded : mppi::critics::WindingCritic`; `controller_server` giữ 20 Hz; `score()` của Winding dưới 1 ms (400 x 35 bước) trên Orin Nano |
| 5 | Thí nghiệm R0–R4 (mục 6) | mỗi ô ít nhất 5 lượt hợp lệ |
| 6 (tùy chọn) | dùng tracker E09.1/2 làm nguồn LiDAR; ưu tiên đi bên phải (`side_prior`); reset cam kết khi odom nhảy | chỉ làm khi R4 tốt hơn R2 ở chỉ số lắc mà không làm `min_dist` xấu đi |

---

## 5. Lệnh chạy mục tiêu (sau bước 4)

Terminal 1 (gói trong `start_winding_nav.sh`):

```bash
bash ~/DynamuhSim-Hardware/stop_robot.sh
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_uros_agent_ws/install/local_setup.bash
source ~/dynamuhsim_agent_ws/install/local_setup.bash
source ~/sllidar_ros2_ws/install/local_setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch dynamuhsim_navigation navigation.launch.py \
  map:=$HOME/maps/school_corridor_v2.yaml keepout_mask:=$HOME/maps/school_corridor_v2_keepout.yaml \
  odom_source:=wheel_ekf use_agent:=true use_lidar:=true use_camera:=true \
  use_depth_costmap:=true use_traversability_costmap:=true use_traversability_safety:=false \
  enable_motor_output:=true auto_authorize_nav:=true \
  social_mode:=winding rviz:=false
```

Terminal 2: E09 perception như README (`dynamic_perception.launch.py`). Bắt buộc phải chạy, vì đây là nguồn
`/perception/human_detections` và `/perception/deskewed_scan`.

---

## 6. Thí nghiệm trên hành lang `school_corridor_v2`

| Mã | `social_mode` | Nội dung |
|---|---|---|
| R0 | `off` | Omni thật (sau H0), không có critic xã hội |
| R2 | `social` | lọc người khỏi costmap + `SocialPredictionCritic` |
| R3 | `winding_paper` | R2 + `WindingCritic` chỉ `J_prog` (`side_weight: 0`) |
| R4 | `winding` | R2 + `WindingCritic` đầy đủ (ý định + yaw + cam kết) |

Kịch bản:

- (b) 1 người đi đối đầu
- (c) người đi đối đầu rồi nhích sang một bên
- (d) "điệu nhảy" đối đầu
- (e) 2 người đi cạnh nhau

Ghi bag `/scan /perception/* /social/* /odometry/filtered /cmd_vel_smoothed /cmd_vel_nav_checked /dynamuhsim/cmd_vel /dynamuhsim/diagnostics`.

Chỉ số:

- `min_dist`
- % thời gian trong vùng thân mật
- thời gian tới đích
- thời gian khựng
- số lần `vy` đổi dấu (|vy| > 0.1) khi người phía trước cách dưới 3 m
- số lần `wz` đổi dấu (|wz| > 0.15)
- tần số thực của `controller_server`

Có thể port `AI4Robotics/scripts/nav_metrics.py` vào `ros2/dynamuhsim_navigation/scripts/`. Loại khỏi thống kê mọi
lượt có `imu_status` lỗi, odom nhảy, hoặc encoder lệch (README E09 mục 2.1).

---

## 7. Rủi ro

- **Đi ngang không thực thi được** vì dead-zone (mục 0). Rủi ro này chặn toàn bộ lợi ích của Winding.
- **Robot chậm hơn người** (0.28 so với khoảng 1.2 m/s). Lợi ích kỳ vọng là chọn phía sớm và không lắc, không phải
  né nhanh. Nếu R3/R4 không khác R2, thử `time_steps: 56` cho **mọi** cấu hình (kể cả R0) và đo lại tần số trên Orin.
- **Người đổi phía đột ngột ở gần:** Winding không giúp được (kịch bản `switch` trong mô phỏng AI4Robotics). Chỉ dựa
  vào `collision_monitor` trên dữ liệu thô.
- **Bánh mecanum trượt khi đi ngang:** odom sai trục y, kéo theo track người trôi và cam kết `lambda_past` sai. Nếu
  thấy người đứng yên mà track trôi khi robot đi ngang, cân nhắc `use_visual_odom:=true`.
- **Keepout và hành lang hẹp:** thưởng `J_prog` có thể đẩy robot sát mép keepout (giống lỗi goal #4). Giảm
  `progress_weight` trước khi giảm `side_weight`.
- **Camera chỉ nhìn phía trước:** người ở bên hông chỉ được thấy qua `leg_pose_tracker`.
- **Port lệch với nguồn:** sửa thuật toán ở AI4Robotics sẽ không tự sang repo này. Ghi commit nguồn trong mỗi tệp
  port; khi đồng bộ thì so sánh theo commit đó.
- **Chế độ web** (`start_web_nav.sh`) giữ `social_mode` mặc định là `off`. Khi muốn bật thì chỉ cần truyền thêm arg,
  nhưng phải kiểm tra web bridge với lệnh có `vy` trước.
