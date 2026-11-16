# DynamuhSim YDLIDAR X3 (ROS 2 Jazzy)

Package cấu hình và launch cho cảm biến **YDLIDAR X3** trên Jetson Orin Nano (Ubuntu 24.04, ROS 2 Jazzy).

## Cấu trúc
- `config/x3.yaml`: Tham số chuẩn cho YDLIDAR X3 (`115200`, `isSingleChannel: true`, `intensity: false`, `sample_rate: 3`, `range_max: 8.0`).
- `launch/ydlidar_x3.launch.py`: Launch `ydlidar_ros2_driver_node` cùng TF tĩnh `base_link -> laser_frame` (chuẩn cú pháp Jazzy, không warning deprecated).
- `udev/99-ydlidar.rules`, `udev/install_udev.sh`: Tạo symlink cố định `/dev/ydlidar` cho CP2102 (`10c4:ea60`).

## Cài đặt vào workspace ROS 2 (`~/ydlidar_ros2_ws`)

Package này được liên kết (symlink) vào `~/ydlidar_ros2_ws/src/dynamuhsim_lidar` để giữ một bản nguồn duy nhất trong repo `DynamuhSim-Hardware`:

```bash
ln -s ~/DynamuhSim-Hardware/ros2/dynamuhsim_lidar ~/ydlidar_ros2_ws/src/dynamuhsim_lidar
cd ~/ydlidar_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

## Chạy driver và kiểm tra `/scan`

Chạy driver (không mở GUI):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch dynamuhsim_lidar ydlidar_x3.launch.py
```

Chạy kèm giao diện RViz2 (trong terminal trên RustDesk hoặc `DISPLAY=:1`):
```bash
ros2 launch dynamuhsim_lidar ydlidar_x3.launch.py rviz:=true
```

Có thể ghi đè cổng nhanh khi chạy (không cần sửa `x3.yaml`):

```bash
ros2 launch dynamuhsim_lidar ydlidar_x3.launch.py port:=/dev/ydlidar
```

Kiểm tra topic (topic `/scan` dùng QoS `BEST_EFFORT`):

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once
```

## Cố định tên thiết bị `/dev/ydlidar`

```bash
bash ~/DynamuhSim-Hardware/ros2/dynamuhsim_lidar/udev/install_udev.sh
ls -l /dev/ydlidar
```

Sau khi xác nhận có `/dev/ydlidar`, có thể đổi `port: /dev/ttyUSB0` trong `config/x3.yaml` thành `port: /dev/ydlidar`.
Nên cắm YDLIDAR X3 vào cổng USB trực tiếp trên Jetson hoặc hub USB có nguồn 5V ngoài để tránh sụt áp / `USB disconnect`.
