# DynamuhSim Navigation (ROS 2 Jazzy)

## Quét bản đồ hành lang bằng LiDAR (`odom_source:=lidar`)

1. Mở SLAM (tự chạy YDLIDAR X3 + ICP LiDAR Odometry + `slam_toolbox` + RViz2):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch dynamuhsim_navigation slam.launch.py
```
*(Nếu chạy thêm ESP32-S3 để lái bằng `teleop_twist_keyboard`, thêm `use_agent:=true` và source `~/dynamuhsim_agent_ws/install/setup.bash` trước).*

2. Đẩy tay chậm hoặc lái thẳng xe dọc hành lang để quét bản đồ.

3. Lưu bản đồ (khi đang mở SLAM, ở terminal khác):
```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/DynamuhSim-Hardware/ros2/dynamuhsim_navigation/maps/corridor --ros-args -p save_map_timeout:=10000.0
```

## Chạy tự hành Nav2 trên bản đồ đã lưu (`room.yaml` hoặc `corridor.yaml`)

1. Khởi chạy Nav2 + YDLIDAR X3 + ESP32-S3 + RViz2:
```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_agent_ws/install/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch dynamuhsim_navigation navigation.launch.py
```
*(Mặc định nạp `maps/room.yaml`; nếu chạy bản đồ khác thêm `map:=.../maps/corridor.yaml`)*.

2. Trên RViz2:
   - Chọn **2D Pose Estimate** kéo mũi tên đặt vị trí/hướng hiện tại của xe trên bản đồ (xem tia đỏ `/scan` khớp vào tường).
   - Chọn **Nav2 Goal** kéo mũi tên chọn điểm đích.
   - `cmd_vel_bridge` tự gửi `zero` để mở chốt `WAITING_ZERO_CMD` trên ESP32-S3 và giữ `vy = 0` khi `allow_strafe:=false`.
