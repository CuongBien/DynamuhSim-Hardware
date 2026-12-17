# DynamuhSim — Tổng hợp E09 (Dynamic Perception & RGB-D Human Detection) và Kiểm thử Hành lang Trường (16–17/12/2026)

Tài liệu này ghi lại toàn bộ các hạng mục đã triển khai, lỗi đã chẩn đoán/sửa, kết quả kiểm thử và lệnh vận hành thực tế trên nhánh `feat/e09-dynamic-perception`.

---

## 1. Phần E09 — Dynamic Environment Perception (đã commit & push)

- **Branch:** `feat/e09-dynamic-perception` (tách từ `feat/e08-advanced-slam` tại `a0cb03f`)
- **Các commit đã push lên `origin`:**
  - `1046d7e` — `feat(perception): add E09.1/E09.2 LiDAR dynamic object detection and tracking` (`23 files changed, 3550 insertions(+)`)
  - `2a2a20f` — `feat(perception): add E09.3 TensorRT FP16 RGB-D human detection` (`16 files changed, 1746 insertions(+), 2 deletions(-)`)

### 1.1. E09.1 + E09.2 — LiDAR Dynamic Object Detection & Tracking (C++)

Package mới độc lập với Nav2: `ros2/dynamuhsim_perception` và `ros2/dynamuhsim_perception_msgs`.

- **Messages (`dynamuhsim_perception_msgs`):**
  - `msg/TrackedObject.msg`: trạng thái tracking (`TRACKING_TENTATIVE=0`, `TRACKING_CONFIRMED=1`, `TRACKING_COASTED=2`), trạng thái chuyển động (`MOTION_UNKNOWN=0`, `MOTION_STATIC=1`, `MOTION_DYNAMIC=2`), vị trí/vận tốc trong `odom`, `radius`, `confidence`, hiệp phương sai `float64[16]`, `age`, `hits`, `missed`.
  - `msg/TrackedObjectArray.msg`: danh sách vật thể theo timestamp scan + `processing_time_ms`.
- **Pipeline C++ (`dynamuhsim_perception`):**
  - `ScanProcessor` (`scan_processor.hpp/.cpp`): lọc khoảng cách (`0.15–8.0 m`), lọc điểm tự chạm khung xe (`robot_half_length_m=0.145`, `robot_half_width_m=0.125`), bù chuyển động nội scan (ego-motion deskewing bằng TF `odom -> base_footprint` tại đầu/giữa/cuối scan + `base_footprint -> laser_frame`, `reverse_beam_time=true` cho RPLIDAR C1).
  - `LocalOccupancyGrid` (`local_occupancy_grid.hpp`): lưới lăn 2D `128 × 128` ô (`0.15 m/ô = 19.2 m`) trong frame `odom`, raycast không gian trống và nền tĩnh để hạn chế cụm tường/cửa sinh vật thể ảo.
  - `ObjectDetector` (`object_detector.hpp/.cpp`): phân cụm Euclidean thích ứng theo khoảng cách, lọc tường phẳng bằng PCA (`filter_flat_walls`), gộp hai chân người (`person_merge_dist_m=0.40`), đánh dấu cụm bị che khuất (`detect_occlusion`).
  - `ObjectTracker` (`object_tracker.hpp/.cpp` + `hungarian.hpp`): Kalman Filter vận tốc không đổi `[x, y, vx, vy]`, gating Mahalanobis (`chi2_gate=18.42`), gán Hungarian, phân loại `UNKNOWN` / `STATIC` / `DYNAMIC` theo tính nhất quán theo thời gian trong `odom`.
  - `DynamicPerceptionNode` (`dynamic_perception_node.hpp/.cpp`): publish `/perception/tracked_objects`, `/perception/markers`, `/perception/deskewed_scan` (`rclcpp::QoS(5).reliable()`).

### 1.2. E09.3 — AI-based RGB-D Human Detection (YOLO26n TensorRT FP16 C++)

- **Messages mới (`dynamuhsim_perception_msgs`):**
  - `msg/HumanDetection.msg`: `class_name`, `class_id`, `confidence`, bbox 2D (`bbox_xmin..ymax`), `position_camera`, `position_odom`, `has_odom_pose`, `depth_m`, `valid_depth_samples`.
  - `msg/HumanDetectionArray.msg`: danh sách detection, `camera_frame_id`, `inference_time_ms`, `processing_time_ms`.
- **Model Deployment (`scripts/build_yolo_trt_engine.sh` & `yolo_trt_engine.*`):**
  - Build TensorRT FP16 engine thuần từ `/home/wina_robot/iot_dev/demo_yolo/yolo26n.onnx` (`images [1, 3, 640, 640]`, `output0 [1, 84, 8400]`, COCO class `0 = person`) bằng `trtexec --fp16 --memPoolSize=workspace:2048M` $\rightarrow$ `~/.dynamuhsim/models/yolo26n_fp16.engine`.
  - Lưu ý kỹ thuật đã xử lý: `trtexec` chỉ nhận hậu tố `M` (`2048M`), truyền `2048MiB` bị parse thành `2048 bytes`. `YoloTrtEngine` dùng TensorRT `10.16.2.10` C++ (`enqueueV3`) và tự nhận biết cả engine thuần (`ftrt`) lẫn `.engine` có header metadata của Ultralytics.
- **RGB-D Localization (`human_localizer.hpp/.cpp`):**
  - Letterbox `640×640` + chuẩn hóa NCHW, giải mã `[1, 4+C, N]` / `[1, N, 4+C]` / `[1, K, 6]` + NMS.
  - Ước lượng depth chống nhảy sang tường phía sau: cắt ROI vùng thân giữa (`roi_width_ratio=0.45`, `roi_y=0.18..0.68`), lọc khoảng `[0.25, 8.0] m`, tách cụm tiền cảnh quanh quantile `0.20` (`+0.45 m`) + lọc ngoại lai MAD, lấy median depth và deproject pinhole sang frame quang học camera.
- **ROS 2 Integration & RViz (`human_detector_node.*`, `perception.rviz`, `dynamic_perception.launch.py`):**
  - Đọc/vẽ `sensor_msgs/msg/Image` trực tiếp bằng OpenCV `4.8` (bỏ `cv_bridge` để tránh xung đột ABI với OpenCV `4.6` của `libcv_bridge.so`).
  - Đồng bộ `ApproximateTime` các topic `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` với QoS `RELIABLE` (`KeepLast(5)`), và tự động bật `align_depth.enable=true` qua `/camera/camera` nếu driver khởi động ở trạng thái `false`.
  - Worker thread bất đồng bộ **1 slot frame mới nhất** (không dồn hàng đợi), transform TF sang `odom` đúng `header.stamp`, publish `/perception/human_detections`, `/perception/human_markers`, `/perception/human_debug_image` (`QoS(2).reliable()`).
  - `perception.rviz`: bật `Map` (`/map`), `RobotModel`, `LaserScan` (`/scan`, đỏ lớn `0.045 m`), `Deskewed LiDAR` (`/perception/deskewed_scan`), `DynamicPerceptionMarkers`, `HumanMarkers` và `HumanCamera`.

### 1.3. Kết quả kiểm chứng E09 đã ghi nhận

- **Unit tests (`colcon test`):** `dynamuhsim_perception` đạt **21/21 GTest pass** (3 `HumanLocalizerTest`, 3 `ScanProcessorTest`, 2 `ObjectDetectorTest`, 13 `ObjectTrackerTest`; báo cáo `22 tests, 0 errors, 0 failures, 0 skipped`).
- **Benchmark `trtexec` (`yolo26n_fp16.engine`):** throughput `253.422 qps`, GPU Compute median `3.92 ms`, Host latency median `4.39 ms`.
- **End-to-end `human_detector_node`:**
  - Với ảnh test (`ROS_DOMAIN_ID=99`, steady-state): inference trung bình `8.81 ms` (`7.55–10.03 ms`), tổng xử lý node `9.21 ms`.
  - Với D435i thực tế (`640×480 rgb8`): phát hiện người, `inference_time_ms = 8.13 ms`, `processing_time_ms = 29.66 ms`.

---

## 2. Phần vận hành, Mapping & Navigation tại trường (17/12/2026)

### 2.1. Các lỗi hạ tầng / phần cứng đã chẩn đoán & xử lý

1. **FastDDS discovery treo cổng `7400` (`robot_state_publisher` / `ekf_node`):**
   - Triệu chứng: mất `RobotModel` trên RViz, không `2D Pose Estimate` được, `dds.udp.7400` kẹt `futex_wait_queue` với `Recv-Q ≈ 212–214 KB` (chạm giới hạn `net.core.rmem_max = 212992`) do phát discovery qua cả Wi-Fi, Tailscale và Docker.
   - Khắc phục: luôn dọn tiến trình & `/dev/shm/fastrtps_*` bằng `stop_robot.sh` và đặt `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` ở mọi terminal.
2. **Lỗi khởi động `micro_ros_agent` & quyền điều khiển khi SLAM:**
   - Thiếu overlay `~/dynamuhsim_uros_agent_ws/install/local_setup.bash` khiến `micro_ros_agent` lỗi `exit code 127` (`libmicro_ros_msgs__rosidl_typesupport_cpp.so` not found).
   - `slam.launch.py` mặc định `auto_authorize_nav:=false` nên `CommandOwner` không cấp lease; cần truyền `auto_authorize_nav:=true` cùng `use_traversability_safety:=false` khi tắt safety.
3. **Lỗi phần cứng phát hiện khi test thực tế:**
   - **Encoder bánh sau trái `RL` (`GPIO 18 / 21`):** bị đứt/lỏng 1 pha làm `inv` tăng liên tục (`1394 -> 1628`), `ticks` đứng yên trong khi PID kích `applied_pwm_RL` lên `-254 / +255` khiến xe quay vòng tròn và `/wheel/odom` trôi >20 m. Người dùng đã xử lý dây nối, sau khi sửa cả 4 bánh đếm đều (`ticks=345356,374399,374537,381394`).
   - **Nguồn động cơ & IMU I2C:** phát hiện một lần mất nguồn cấp vào L298N (`PWM = 255` cả 4 bánh nhưng encoder đứng yên `0` tick trong 4s) và một lần IMU rớt khỏi bus I2C giữa chừng (`imu_status: PROBE_NACK_ADDR`, `imu_age_ms: 65511`).

### 2.2. Mapping lại hành lang & Keepout Mask mới

- **Bản đồ đã lưu trong `/home/wina_robot/maps/`:**
  - `school_corridor_20261217_134421.{pgm,yaml}` (`1095 × 521` @ `0.030 m/pix`) — bản chạy bị lệch ~1.5–2 m khi quay đầu 180° do `slam_toolbox.yaml` giới hạn `loop_search_maximum_distance: 1.5`.
  - `school_corridor_v2.{pgm,yaml}` (`1066 × 647` @ `0.030 m/pix`, `origin: [-0.475, -13.453, 0]`) — bản đồ sạch, không tường kép, quét hành lang chính ~26.3 m + nhánh hành lang nhỏ bên phải.
- **Keepout Mask (`school_corridor_v2_keepout.{pgm,yaml}`):**
  - Nhị phân thuần `0 / 255`, đã kiểm chứng bằng `dynamuhsim_control.keepout.validate_mask` (`validate_mask OK`, `Allowed = 8.43%`).
  - Chặn toàn bộ dãy lan can phía trên (+ đệm an toàn ~15–20 cm), các cửa hở/mép biên, và vùng cầu thang bên phải (`y >= 245, x < 840`, đã nới lùi ~48 cm vào sảnh phẳng để tránh vướng footprint ở góc cua nhưng vẫn chặn >1 m trước bậc/lan can cầu thang), chỉ giữ thông hành lang chính + hành lang nhỏ bên phải.

### 2.3. Audit & sửa pipeline Camera RGB-D Costmap (`dynamuhsim_navigation`, đang ở working tree chưa commit)

Trong buổi kiểm tra `navigation.launch.py`, phát hiện và sửa 3 điểm trong `ros2/dynamuhsim_navigation/` (đã build và chạy `pytest` `tests/test_depth_costmap.py` + `tests/test_rgbd_robustness.py`: **5 passed in 4.44s**):

1. `src/rgbd_obstacle_cloud_node.cpp`: đổi QoS nhận depth/camera_info/cloud từ `SensorDataQoS()` (`BEST_EFFORT`) sang `rclcpp::QoS(rclcpp::KeepLast(5)).reliable()` để khớp RealSense và hết lỗi timeout `1.03–1.15s` / trạng thái `RECOVERING`.
2. `config/depth_voxel_costmap.yaml`: bổ sung nguồn `depth_mark` (`/camera/obstacles_cloud`) và `depth_clear` (`/camera/clearing_cloud`) vào `global_costmap.obstacle_layer` (trước đó camera chỉ cập nhật `local_costmap`, không cập nhật `global_costmap`).
3. `rviz/nav2.rviz`: bật mặc định `DepthObstacles` (`Value: true`).

*(Ngoài ra working tree `ros2/dynamuhsim_navigation/` còn chứa 6 file đã sửa trước đó từ tối 16/12: `nav2_mecanum.yaml`, `ros_node.py`, `navigation.launch.py`, `rviz_navigation.launch.py`, `cmd_mux_node.py`, `test_e07_compat.py`.)*

### 2.4. Kết quả chạy Autonomous Navigation trên `school_corridor_v2`

- **Goal #1 (`0.16 -> 1.42`), Goal #2 (`1.49 -> 0.10`), Goal #3 (`0.00 -> 25.34, -6.31` vào cuối hành lang nhỏ bên phải):** đều **`Goal succeeded`**, `rgbd_obstacle_cloud_node` không còn timeout trong lúc chạy.
- **Goal #4 (quay về `25.35, -6.28 -> 0.62, -0.13`):** thất bại tại `(21.263, -0.901)` (`Controller patience exceeded` / `Goal failed`) do trùng thời điểm IMU rớt I2C (`PROBE_NACK_ADDR`) và footprint chạm mép keepout cầu thang cũ (`y = 229`) — mép keepout đã được nới sang `y >= 245` ngay sau đó.

---

## 3. Lệnh chạy nhanh

### 3.1. Chạy E09 Perception (LiDAR Tracker + YOLO26n TensorRT + RViz2)

**Terminal 1 (Robot + Nav2 + D435i):**
```bash
bash ~/DynamuhSim-Hardware/stop_robot.sh
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_uros_agent_ws/install/local_setup.bash
source ~/dynamuhsim_agent_ws/install/local_setup.bash
source ~/sllidar_ros2_ws/install/local_setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
M=$HOME/maps/school_corridor_v2.yaml
K=$HOME/maps/school_corridor_v2_keepout.yaml
A="map:=$M keepout_mask:=$K odom_source:=wheel_ekf"
B="use_agent:=true use_lidar:=true use_camera:=true"
C="use_depth_costmap:=true"
D="use_traversability_costmap:=true"
E="use_traversability_safety:=false"
F="enable_motor_output:=true auto_authorize_nav:=true"
G="rviz:=false"
P=dynamuhsim_navigation
L=navigation.launch.py
ros2 launch $P $L $A $B $C $D $E $F $G
```

**Terminal 2 (Perception E09.1–E09.3 + RViz2):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
P=dynamuhsim_perception
L=dynamic_perception.launch.py
ros2 launch $P $L rviz:=true
```
*(Nếu chỉ muốn test Nav2 với `nav2.rviz`, đổi `G="rviz:=true"` ở Terminal 1 và bỏ Terminal 2.)*
