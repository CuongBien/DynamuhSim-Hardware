# DynamuhSim Bringup & Description (ROS 2 Jazzy)

## 1. Cập nhật kích thước thật của robot
Chỉnh một nơi duy nhất tại:
`ros2/dynamuhsim_description/config/dimensions.yaml`

Sau đó symlink và build trong workspace:
```bash
cd ~/ydlidar_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select dynamuhsim_description dynamuhsim_bringup --symlink-install
```

## 2. Chạy riêng RealSense D435i (RGB + Depth + PointCloud) để xem qua RustDesk / RViz2
```bash
source /opt/ros/jazzy/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch dynamuhsim_bringup camera_d435i.launch.py rviz:=true
```
Hoặc dùng app chính hãng Intel:
```bash
realsense-viewer
```

## 3. Chạy đồng thời LiDAR X3 + Camera D435i + URDF/TF trên RViz2
```bash
source /opt/ros/jazzy/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch dynamuhsim_bringup robot.launch.py use_lidar:=true use_camera:=true use_ekf:=false use_odom:=false rviz:=true
```

## 4. Chạy full stack (khi đã bật `/dynamuhsim/joint_states` ở Bước 1)
```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_agent_ws/install/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch dynamuhsim_bringup robot.launch.py use_agent:=true use_lidar:=true use_camera:=true rviz:=true
```

## E08.6D — Adaptive odometry thời gian thực

Bringup dùng `adaptive_odom_mode:=shadow` mặc định với Wheel/IMU EKF. D1 xử lý
scan C1 mới nhất, giữ timestamp của scan, dùng dải 0,12–8 m và chỉ chờ ngắn khi
có khả năng lấy được prior đúng thời điểm. Frontend đăng
`/odometry/adaptive` với pose trong `adaptive_odom`. Trong shadow, EKF sở hữu
`/odometry/filtered` và TF `odom → base_footprint`.

```bash
ros2 launch dynamuhsim_navigation slam.launch.py \
  odom_source:=wheel_ekf use_agent:=true use_depth_costmap:=true
```

Lệnh trên ghép shadow, SLAM Toolbox và depth perception E08.2. Có thể dùng
`odom_source:=wheel_ekf` tương tự trong `navigation.launch.py`. Khi đã kiểm tra
shadow trên robot, chọn `odom_source:=adaptive` hoặc
`adaptive_odom_mode:=active` khi launch bringup. Trong active, EKF cấp
`/odometry/ekf` và supervisor sở hữu duy nhất odometry cùng TF chuẩn. Supervisor
ghép pose theo timestamp scan, áp dụng hiệu chỉnh D1 có giới hạn và tiếp tục
tích phân gia số EKF qua lần chuyển nguồn. Nếu EKF dừng hoặc mất cả encoder và IMU,
TF ngừng cập nhật và health báo nguồn pose không khả dụng. Giữa các scan, EKF cập nhật output ở tần
số cấu hình của nó; hiệu chỉnh D1 theo tần số C1.

Trong một phiên active, đặt `prefer_adaptive` về `false` để yêu cầu EKF, và
đặt về `true` để cho phép phục hồi D1 khi scan khỏe liên tiếp.

```bash
ros2 param set /odometry_health_supervisor prefer_adaptive false
ros2 topic echo /odometry/health
```

`/odometry/health` báo nguồn đang chọn, tuổi dữ liệu, lỗi ICP, pose jump và
P95 trên cửa sổ mẫu gần nhất. `/odometry/adaptive/diagnostics` giữ số liệu từng
scan. Khi đo latency, dùng `scan_to_adaptive_p95_ms` để tính cả khoảng thời
gian từ stamp LiDAR. `frontend_compute_p95_ms` đo bước xử lý frontend.
Tham số ban đầu nằm trong `config/adaptive_online.yaml` và có thể nạp qua
`adaptive_params_file` của robot bringup.

### Kiểm chứng triển khai

Lượt shadow 32 giây trên Jetson Orin Nano dùng C1, encoder, IMU thân xe và
D435i thật. Các topic cảm biến được chuyển tiếp sang miền ROS riêng. Robot
đứng yên trong lượt đo.

| Chỉ số | Kết quả |
| --- | ---: |
| Tần số odometry D1 | 10,00 Hz |
| P95 xử lý frontend | 7,97 ms |
| P95 chờ trong hàng đợi | 4,37 ms |
| P95 từ timestamp scan đến odometry | 118,21 ms |
| Tần số point cloud vật cản E08.2 thu được | 7,22 Hz |
| Nguồn DDS quan sát được cho `odom → base_footprint` | 1 · EKF |

Trong miền ROS thử lỗi với dữ liệu tổng hợp, chế độ active duy trì một nguồn
DDS cho TF và xuất 504 pose. Supervisor phát hiện mất LiDAR, scan trễ, ICP
thiếu hình học và pose jump được chèn. Chuyển sang EKF, yêu cầu EKF thủ công
và phục hồi D1 đều nằm trong cùng hệ tọa độ. Bước vị trí lớn nhất giữa hai
pose liên tiếp là 5,87 mm. Khi mất cả encoder lẫn IMU quá thời gian cho phép,
supervisor dừng xuất pose mới và tiếp tục khi dữ liệu hợp lệ trở lại. Các
lượt kiểm tra trên robot dùng shadow và giữ EKF làm nguồn TF chính.

Lượt 35 giây qua `slam.launch.py` phát 23 bản đồ và nhận 314 point cloud
vật cản E08.2. D1 phát 10,00 Hz, P95 xử lý 8,04 ms và P95 từ stamp scan
đến odometry 114,46 ms. Trong lượt này base báo `PROBE_NACK_ADDR`,
`imu_initialized=false` và phát 0 mẫu IMU dù đồng bộ thời gian và encoder
vẫn hoạt động. Supervisor báo `incomplete_motion_prior`; EKF tiếp tục cấp
TF trong shadow. Kiểm thử launch Nav2 xác nhận các mode Wheel/IMU và
adaptive đều dùng `/odometry/filtered` cùng cấu hình VoxelLayer E08.2.

Kiểm tra lại D.4A ghi nhận firmware báo `imu_initialized=true`,
`imu_status=OK`, có bản tin IMU và encoder mới. Lượt bringup thật nhận
115 scan dùng `wheel_imu_prior` và chuyển sang `shadow_healthy`.

Phiên chờ teleop D.4B có `shadow_healthy` và đã kết thúc sau 150 giây
quan sát. Không ghi nhận chuyển động của encoder. D.4B–D.4D vẫn chờ đường
điều khiển Manual/teleop và bản đồ, pose đích đã được kiểm tra tại chỗ.
