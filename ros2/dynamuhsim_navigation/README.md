# DynamuhSim Navigation (ROS 2 Jazzy)

## E05 — Định vị AMCL trên bản đồ đã lưu

Dừng phiên SLAM mapping và các launch robot cũ. Source ROS 2 Jazzy, các
overlay micro-ROS agent, YDLIDAR và workspace đã build các package của repo.
Giữ file YAML và ảnh PGM hoặc PNG đi kèm trong cùng thư mục.

```bash
ros2 launch dynamuhsim_navigation localization.launch.py \
  map:="$HOME/hallway_indoor_20261122_164507.yaml"
```

Launch chạy map server, AMCL với `nav2_amcl::OmniMotionModel`, wheel odometry
và LiDAR X3 ở độ phân giải góc cố định. AMCL phát `map → odom`, wheel odometry
phát `odom → base_footprint` và robot description cung cấp TF của LiDAR.

1. Đặt robot đứng yên gần một góc hoặc cửa dễ nhận ra. Trong RViz, dùng **2D
   Pose Estimate** để đặt vị trí và hướng thực tế. Chờ scan đỏ khớp tương đối
   với tường. Có thể xem kết quả bằng `ros2 topic echo /amcl_pose` và kiểm tra
   TF bằng `ros2 run tf2_ros tf2_echo map base_footprint`.
2. Khi đã khởi tạo, mở hai terminal đã source môi trường rồi chạy lần lượt
   bridge và teleop. Dùng `i` để tiến, `j`/`l` để xoay và `Space` để dừng.

   ```bash
   ros2 run dynamuhsim_navigation cmd_vel_bridge_node.py --ros-args \
     -p allow_strafe:=false -p max_vx:=0.42 -p max_wz:=1.0
   ```

   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
     -p speed:=0.42 -p turn:=1.0
   ```

3. Dừng robot, khởi động lại launch E05 với cùng YAML và đặt lại tư thế bằng
   **2D Pose Estimate**. Xác nhận robot và scan tiếp tục bám bản đồ khi điều
   khiển bằng tay.

## E06.1 — Kiểm tra footprint, costmap và đường đi Nav2

Để dùng lại sau khi khởi động Jetson, build workspace dưới thư mục home
một lần. Source `install/setup.bash` của workspace trong mỗi terminal.

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/dynamuhsim_agent_ws/install/setup.bash"
source "$HOME/ydlidar_ros2_ws/install/setup.bash"
mkdir -p "$HOME/dynamuhsim_ros2_ws"
cd "$HOME/dynamuhsim_ros2_ws"
colcon build --base-paths "$HOME/DynamuhSim-Hardware/ros2" --symlink-install
```

Chạy E05, chọn **2D Pose Estimate** và đợi tia quét khớp vách. Đóng cửa
sổ RViz của E05 nếu muốn xem riêng cửa sổ E06.1, đồng thời giữ launch E05 chạy.
Trong terminal khác đã source workspace, chạy:

```bash
ros2 launch dynamuhsim_navigation costmap_check.launch.py
```

Planner NavFn sở hữu global costmap trong frame `map`; controller MPPI sở
hữu local costmap cuộn trong frame `odom`. Cả hai dùng chung cấu hình
`config/nav2_mecanum.yaml`. MPPI dùng `/wheel/odom` và mô hình
`DiffDrive` cho phép thử không strafe. Đầu ra vận tốc của controller được
tách sang `/e06/check_cmd_vel`. Giữ teleop và bridge điều khiển tắt trong lượt này.

1. Khi robot đứng yên, kiểm tra viền xanh **Padded Footprint** bao cả bốn bánh.
   Kích thước robot là 25,5 × 22 cm. Với 2 cm đệm mỗi phía, viền công bố có
   kích thước 29,5 × 26 cm.
2. Đặt thùng carton cao qua mặt phẳng quét (khoảng 24 cm từ sàn), ở trong
   vùng local costmap và trước một vách nhìn thấy được. Kiểm tra các chấm đỏ
   chạm thùng, ô vật cản xuất hiện và có vùng chi phí bao quanh. Nhấc thùng
   ra để LiDAR nhìn lại vách phía sau, rồi kiểm tra các ô cũ biến mất.
3. Bật **Global Costmap** để đối chiếu với bản đồ đã lưu. Chọn **2D Goal Pose**
   trong cửa sổ E06.1 và kéo mũi tên tại một điểm trống cách robot khoảng
   1–2 m. Công cụ này chỉ gọi `ComputePathToPose`. Đường xanh **Planned Path**
   phải xuất hiện và robot đứng yên. Terminal E06.1 báo kết quả của mỗi lần
   yêu cầu tính đường.

Có thể dùng `rviz:=false` rồi nạp preset `rviz/costmap_check.rviz` trong
cửa sổ RViz đang mở. Dùng `ros2 topic info /dynamuhsim/cmd_vel -v` để kiểm
tra số publisher bằng 0. ESP32 có thể hiện là subscriber.

## E06.2 — Lượt tự hành 0,5 m có giám sát

Giữ E05 và kiểm tra chấm LiDAR khớp vách. Dừng launch E06.1 cùng teleop
và bridge cũ. Đánh dấu A và B cách nhau 0,50 m trên sàn, đặt robot tại A
và căn hướng thẳng đến B. Người giám sát đứng cạnh công tắc ngắt nguồn motor.

Launch E06.2 mặc định chuyển đầu ra bridge sang `/e062/dry_run_motor_cmd_vel`.
Chỉ chọn topic của ESP32 sau khi khu vực đã sẵn sàng và bạn đã kiểm tra
nguồn lệnh, pose và công tắc ngắt motor.

```bash
source "$HOME/dynamuhsim_ros2_ws/install/setup.bash"
ros2 launch dynamuhsim_navigation first_navigation.launch.py \
  motor_cmd_topic:=/dynamuhsim/cmd_vel
```

Sau khi báo `Managed nodes are active`, mở terminal khác và chạy đúng
một lượt. Nhấn Ctrl+C trong terminal của bài thử để yêu cầu hủy goal.
Dùng công tắc ngắt nguồn motor nếu cần dừng ngay.

```bash
source "$HOME/dynamuhsim_ros2_ws/install/setup.bash"
set -o pipefail
ros2 run dynamuhsim_navigation first_navigation_trial.py --confirmed \
  | tee "$HOME/e062_trial_$(date +%Y%m%d_%H%M%S).log"
```

MPPI chạy `DiffDrive` với profile mặc định `drive_profile:=pwm45` (`vx_max=0.27`,
`wz_max=0.35`, `vy_max=0`): bridge bù dead-zone đẩy lệnh tiến sang `0.45 m/s`
(~`126/255` PWM) khi `vx >= 0.04 m/s`, đồng thời giữ giới hạn xoay thấp `<= 0.35 rad/s`.
Cây hành vi chỉ tính đường và bám đường; progress checker yêu cầu tối thiểu
5 cm trong 8 giây. Nếu muốn chạy thử profile không bù dead-zone (`<= 0.10 m/s`),
truyền `drive_profile:=limited` kèm `--limited`.
So sánh quãng đường và hướng đo bằng dấu sàn với báo cáo từ encoder và AMCL.

## E06.3 — Đặt goal trực tiếp trên RViz (`rviz_navigation.launch.py`)

Dừng launch E06.2 cũ trước (giữ phiên E05 `localization.launch.py` chạy nền), sau đó mở:

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/setup.bash
ARG="motor_cmd_topic:=/dynamuhsim/cmd_vel"
ros2 launch dynamuhsim_navigation rviz_navigation.launch.py $ARG
```

Launch mở `planner_server`, `controller_server` (MPPI), `velocity_smoother`,
`behavior_server`, `bt_navigator` (có replanning mặc định và nhận `/goal_pose`
từ công cụ **Nav2 Goal** trên `rviz/nav2.rviz`), và `cmd_vel_bridge` với bù
dead-zone cho cả tiến/lùi (`min_vx_active=0.42..0.48`) và xoay tại chỗ
(`min_wz_active=2.6..3.0` khi `vx=0`). Luôn thử trước ở hành lang trống
(`1–2 m`) và giữ công tắc ngắt nguồn motor trong tầm tay.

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
