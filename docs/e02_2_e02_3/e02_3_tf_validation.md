# E02.3 — TF Integration Validation & Acceptance Record

Date: 2026-11-20 (+07)  
Packages built & validated: `dynamuhsim_description`, `dynamuhsim_lidar` (`colcon build --symlink-install`, `0.66 s`)

## 1. Static URDF & Numeric Joint Verification

Validated with Python `yaml.safe_load`, `xacro`, `xml.etree.ElementTree`, and `check_urdf`:
- Duplicate link/joint check: `0` duplicates (`9` links, `8` joints, valid single-root tree at `base_footprint`).
- `base_joint`: `base_footprint -> base_link`, `xyz = [0.0, 0.0, 0.031]`, `rpy = [0.0, 0.0, 0.0]`.
- Wheel joints relative to `base_link`:
  - `front_left_wheel_joint`: `[0.055, 0.09, 0.0]`
  - `front_right_wheel_joint`: `[0.055, -0.09, 0.0]`
  - `rear_left_wheel_joint`: `[-0.055, 0.09, 0.0]`
  - `rear_right_wheel_joint`: `[-0.055, -0.09, 0.0]`
- `laser_joint`: `base_link -> laser_frame`, `xyz = [0.06, 0.0, 0.209]`, `rpy = [0.0, 0.0, 3.141592653589793]`.
- Standalone `ydlidar_x3.launch.py` YAML loader `_load_lidar_static_tf()`: `(0.06, 0.0, 0.209, 0.0, 0.0, 1.0, 6.123e-17)`.

## 2. Expected vs Observed Runtime Transforms (`tf2_echo`)

### `base_footprint -> base_link`
- Expected: `Translation [0.000, 0.000, 0.031]`, identity rotation.
- Observed:
```text
At time 0.0
- Translation: [0.000, 0.000, 0.031]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
- Rotation: in RPY (degree) [0.000, -0.000, 0.000]
```

### `base_link -> laser_frame`
- Expected: `Translation [0.060, 0.000, 0.209]`, `Quaternion (xyzw) [0.000, 0.000, 1.000, 0.000]`, `Yaw = 180.000 deg`.
- Observed (both `display.launch.py` standalone and integrated with `ydlidar_x3.launch.py use_static_tf:=false`):
```text
At time 0.0
- Translation: [0.060, 0.000, 0.209]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 1.000, 0.000]
- Rotation: in RPY (radian) [0.000, -0.000, 3.142]
- Rotation: in RPY (degree) [0.000, -0.000, 180.000]
- Matrix:
 -1.000 -0.000  0.000  0.060
  0.000 -1.000  0.000  0.000
  0.000  0.000  1.000  0.209
  0.000  0.000  0.000  1.000
```

### `base_footprint -> laser_frame`
- Expected: `Translation [0.060, 0.000, 0.240]`, `Yaw = 180.000 deg`.
- Observed:
```text
At time 0.0
- Translation: [0.060, 0.000, 0.240]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 1.000, 0.000]
- Rotation: in RPY (degree) [0.000, -0.000, 180.000]
```

## 3. TF Ownership, `/scan` QoS & TF Frame Tree

During integrated run (`display.launch.py` + `ydlidar_x3.launch.py use_static_tf:=false` with `/dev/ydlidar`):
- `ros2 topic info /tf_static -v`: `Publisher count: 1`, `Node name: robot_state_publisher` (QoS `RELIABLE`, `TRANSIENT_LOCAL`). No duplicate `static_tf_pub_laser`.
- `ros2 topic info /scan -v`: `Publisher count: 1`, `Node name: ydlidar_ros2_driver_node`, QoS `BEST_EFFORT` / `VOLATILE`.
- Sample `/scan` message: `header.frame_id: laser_frame`, `angle_min: -3.14159`, `angle_max: 3.14159`, `range_min: 0.10`, `range_max: 8.0`, `718` beams.
- `ros2 run tf2_tools view_frames`: exported `frames_2026-11-20_22.06.26.pdf` and `.gv` confirming complete tree (`base_footprint -> base_link -> {laser_frame, camera_link, imu_link, 4 wheel links}`).

## 4. RViz & Physical 4-Direction Acceptance

- **User physical verification (2026-11-20 21:44 +07)**: Operator ran the integrated RViz (`Fixed Frame = base_link`) and physical 4-direction acceptance checks and confirmed **all 8/8 E02.2–E02.3 criteria passed** (`"nghiệm thu okay hết rồi"`).
- Note: Numerical `tf2_echo`, `/tf_static`, `/scan`, and `view_frames` outputs above were directly captured in agent tool runs; the RViz `RobotModel` / `LaserScan` visual inspection and 4-direction physical obstacle orientation check were verified by the operator on the live hardware setup.

## 5. Reference Runtime Commands

Integrated 3-terminal verification (with RViz preset `sensors_view.rviz`, then set `Fixed Frame = base_link`):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch dynamuhsim_description display.launch.py
ros2 launch dynamuhsim_lidar ydlidar_x3.launch.py use_static_tf:=false
rviz2 -d ~/DynamuhSim-Hardware/ros2/dynamuhsim_bringup/rviz/sensors_view.rviz
```
Single-command equivalent:
```bash
ros2 launch dynamuhsim_bringup robot.launch.py use_odom:=false use_ekf:=false rviz:=true
```
