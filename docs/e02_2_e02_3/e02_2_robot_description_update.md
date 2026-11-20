# E02.2 — Robot Description V0.1 Update

Date: 2026-11-20 (+07)  
Workspace: `/home/wina_robot/DynamuhSim-Hardware` & `~/ydlidar_ros2_ws` (ROS 2 Jazzy, Jetson Orin Nano)

## 1. Pre-Change Audit

### Git & Workspace Baseline
Existing local changes present prior to E02.2–E02.3 were inspected and preserved:
- `ros2/dynamuhsim_lidar/config/x3.yaml`: `fixed_resolution: false` (validated E01.4A LiDAR parameter — untouched).
- `ros2/dynamuhsim_lidar/launch/e01_4a.launch.py`, `ros2/dynamuhsim_lidar/rviz/e01_4a.rviz`: E01.4A diagnostic utilities (untouched).
- `ros2/dynamuhsim_navigation/`: Nav2 / SLAM package outside E02.2–E02.3 scope (untouched in this task; already configured with `0.255 x 0.220 m` footprint).

### Package & Dependency Audit
- `ros2/dynamuhsim_description/package.xml` & `CMakeLists.txt`: installs `config`, `launch`, `urdf` to `share/dynamuhsim_description`; depends on `robot_state_publisher`, `joint_state_publisher`, `xacro`, `rviz2`.
- `ros2/dynamuhsim_description/launch/display.launch.py`: declares `model`, `dimensions_file`, `use_joint_state_publisher` (default `"true"`), `joint_states_topic` (default `"/joint_states"`), `rviz` (default `"false"` — opens empty RViz2 with no `-d` preset when enabled).
- `dimensions.yaml` consumers:
  1. `ros2/dynamuhsim_description/urdf/dynamuhsim.urdf.xacro`: consumes `chassis.*`, `wheels.*`, `lidar.*`, `camera.*`, `imu.*`.
  2. `ros2/dynamuhsim_bringup/scripts/mecanum_odom_node.py`: consumes only `wheels.radius`, `wheels.half_length`, `wheels.half_width` (does not depend on `chassis.*`).
  3. `ros2/dynamuhsim_bringup/launch/robot.launch.py`: passes `dimensions.yaml` to `mecanum_odom_node.py` and invokes `display.launch.py` + `ydlidar_x3.launch.py` (`use_static_tf:=false`).
- `laser_frame` TF publishers found before update:
  1. `dynamuhsim.urdf.xacro` (`laser_joint` published via `robot_state_publisher`).
  2. `ros2/dynamuhsim_lidar/launch/ydlidar_x3.launch.py` (`static_tf_pub_laser` with obsolete `[0.0, 0.0, 0.02]` identity TF when `use_static_tf:=true`).

## 2. Geometry Reconciliation (Prototype V0.1)

| Component | Baseline Value | Prototype V0.1 Value | Notes |
|---|---|---|---|
| Chassis plate L × W | `0.260 × 0.220 m` | `0.255 × 0.150 m` | Measured deck plates |
| Outer envelope L × W | `0.260 × 0.220 m` | `0.255 × 0.220 m` | Retained separately as `envelope_length`, `envelope_width` |
| Deck plate heights from floor | `0.025–0.140 m` box | `0.050, 0.130, 0.210 m` | Three decks; `ground_clearance: 0.050 m` not yet verified against lowest protruding part |
| Wheel radius / width | `0.030 / 0.030 m` | `0.031 / 0.025 m` | Matches 62 mm Mecanum wheels |
| Wheel half_length / half_width | `0.100 / 0.100 m` | `0.055 / 0.090 m` | Wheelbase `0.110 m`, track width `0.180 m` |
| LiDAR XYZ (floor ref) | `[0.070, 0.000, 0.162] m` | `[0.060, 0.000, 0.240] m` | Moved from level 2 to level 3; `z_relative = 0.240 - 0.031 = 0.209 m` |
| LiDAR RPY | `[0.0, 0.0, 0.0] rad` | `[0.0, 0.0, pi] rad` | Nominal `yaw = pi` from E01.4A (`roll`, `pitch` provisional) |

Discrepancy preserved intentionally: wheel outer width derived from `2 * half_width + width = 0.180 + 0.025 = 0.205 m` differs from reported outer envelope width `0.220 m`; not silently reconciled, and conservative `0.255 × 0.220 m` footprint is retained for navigation (`ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml`).

## 3. Implementation Decisions

1. **`ros2/dynamuhsim_description/config/dimensions.yaml`**
   - Kept all existing top-level and nested keys (`chassis.{length, width, height, ground_clearance}`, `wheels.*`, `lidar.*`, `camera.*`, `imu.*`) so existing Xacro and `mecanum_odom_node.py` remain 100% compatible.
   - Added explicit `envelope_length: 0.255` and `envelope_width: 0.220` plus comments distinguishing chassis plate width (`0.150 m`) from outer robot envelope (`0.220 m`).
   - Marked LiDAR `roll`/`pitch` as provisional and preserved `camera`/`imu` baseline parameters as uncalibrated/unverified.

2. **`ros2/dynamuhsim_description/urdf/dynamuhsim.urdf.xacro`**
   - Modified existing Xacro incrementally without rewriting frame or joint names (`base_footprint`, `base_link`, 4 wheel links/joints, `laser_frame`, `camera_link`, `imu_link`).
   - Replaced single solid chassis `<visual>` with 3 `deck_plate` visuals at `0.050`, `0.130`, `0.210 m` from floor (`z_from_floor - wheel_r`) and 4 `corner_standoff` visuals using measured pole diameter `0.003 m` (`standoff_r = 0.0015 m`).
   - Documented `plate_t = 0.004 m` and `standoff_dx`/`standoff_dy` as unmeasured provisional visualization placeholders, and preserved `z_relative = z_from_floor - wheel_r` for all sensors.
   - Added comment distinguishing visual plates, collision envelope (`chassis_l × chassis_w × body_h`), and conservative Nav2 footprint (`0.255 × 0.220 m`).

3. **`ros2/dynamuhsim_lidar/launch/ydlidar_x3.launch.py` & `rviz/ydlidar_x3.rviz`**
   - Preserved `use_static_tf` argument (`default_value="true"` for backward compatibility; integrated `robot.launch.py` passes `use_static_tf:=false`).
   - Replaced hard-coded `[0.0, 0.0, 0.02]` identity static TF with `_load_lidar_static_tf()`, reading `dimensions.yaml` from `dynamuhsim_description` (`0.060, 0.0, 0.209`, quaternion `[0.0, 0.0, 1.0, 0.0]`) with matching fallback if `dynamuhsim_description` is absent.
   - Updated standalone `rviz/ydlidar_x3.rviz` Fixed Frame from `base_link` to `laser_frame` so standalone LiDAR testing needs no body TF.

## 4. Compatibility Concerns & Remaining Limitations

- **Mecanum wheel odometry coupling**: `mecanum_odom_node.py` loads `dimensions.yaml`; updating wheel geometry updates wheel kinematic radius (`0.031 m`) and `half_length`/`half_width` automatically when `use_odom:=true`.
- **Unverified / provisional parameters**:
  - `chassis.ground_clearance` (`0.050 m`) not yet checked against lowest protruding hardware under the lower deck.
  - `plate_t` (`0.004 m`) and corner standoff XY positions in Xacro are visual placeholders.
  - `lidar.roll` (`0.0`) and `lidar.pitch` (`0.0`) are provisional until physical tilt/levelness is checked.
  - `camera` (`z_from_floor: 0.360 m`) and `imu` (`x: 0.005, z_from_floor: 0.060 m`) remain uncalibrated.
  - No inertial/mass or CAD mesh models added (intentional for V0.1).
