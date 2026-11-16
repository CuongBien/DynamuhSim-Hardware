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
