# DynamuhSim Navigation (ROS 2 Jazzy)

Xem [hướng dẫn quét bản đồ, lưu số phòng và chạy Nav2 trên Jetson](../../HUONG_DAN_MAP_NAV2.md).
Chi tiết về [điểm phòng](README_ROOMS.md).

## RViz nhận goal nhưng robot đứng yên (`Failed to make progress`)

`drive_mode` mặc định là `mecanum`; `diff_drive` chỉ chạy khi truyền tham số này.
MPPI `Omni` và `velocity_smoother` phải cùng cho phép trục ngang.
Mecanum chạy kiểu hỗn hợp: khi còn xa đích (> 0.8 m) `PathAngleCritic` giữ đầu xe
theo đường đi như diff-drive; trong 0.8 m cuối hoặc khi phải né vật cản, xe được đi
ngang (`vy_max=0.18 m/s`) và lùi ngắn (`vx_min=-0.12 m/s`). Tăng `vy_std` thì xe đi
ngang nhiều hơn, giảm thì ít hơn. Khi không tiến triển trong 8 giây, `config/navigate_with_backoff.xml`
cho xe lùi 0.30 m ngay rồi thử lại. Nếu vẫn kẹt, các lần sau lần lượt là xóa costmap rồi chờ 2 giây, tối đa 20 lần cho cả chuyến. Bị người chắn hết lối thì xe giữ đường cũ và chờ tới 20 giây.
Smoother phải cho `vx` âm thì lệnh lùi mới tới motor. Kiểm tra thứ tự này, không cần robot, bằng
`ROS_DOMAIN_ID=<miền trống> python3 tests/check_recovery_tree.py`.
Chấm đen của bản đồ nằm dưới thân xe không còn khóa xe: `traversability_layer` coi ô dưới thân là trống
(`clear_footprint`, cần `use_traversability_costmap:=true`, bản web bật sẵn). Kiểm tra bằng `tests/check_map_specks.py`, chạy cùng cách.

Dự báo người bằng AI (`social_mode:=mppi`, V3) bật mặc định ở `navigation`, `rviz_navigation` và
`first_navigation`. `social_weight` (mặc định 8.0) là trọng số chi phí dự báo trong MPPI.
Tắt bằng `social_mode:=off`. Xem [SOCIAL_V3.md](../../docs/SOCIAL_V3.md).
Mọi launch dùng chung các giá trị này. Với `use_traversability_safety`, bộ kiểm tra sàn
vẫn có quyền chặn lệnh đi ngang hoặc lùi vào chỗ camera chưa thấy sàn.
Nếu smoother giữ các giới hạn ngang
bằng 0, lệnh đi ngang từ MPPI bị triệt tiêu hoàn toàn và Nav2 có thể liên
tục replanning rồi báo không tiến triển. `allow_strafe:=false` trong
`navigation.launch.py` chuyển cả MPPI sang `DiffDrive` và khóa trục ngang
của smoother để controller không lập kế hoạch bằng trục đã bị vô hiệu hóa.

Sau khi sửa cấu hình, khởi động lại launch đang dùng để nạp tham số mới,
đặt **2D Pose Estimate**, đợi scan khớp bản đồ rồi mới chọn **Nav2 Goal**.
Giữ nguyên map, keepout và các tùy chọn sensor của phiên đã cấu hình.

Để kiểm tra luồng lệnh mà không tự phát lệnh vận tốc, xem lần lượt
`/cmd_vel_nav` → `/cmd_vel_smoothed` → `/cmd_vel_nav_checked` →
`/cmd_vel_mux` → `/dynamuhsim/cmd_vel`. Đây là tuyến mặc định khi
`use_traversability_safety:=false`. Nếu đã có lệnh ở đầu tuyến nhưng cuối
tuyến vẫn bằng 0, đối chiếu `/command_mux/diagnostics`,
`/collision_monitor_state` và `/dynamuhsim/diagnostics`; kiểm tra quyền
điều khiển, nguồn lệnh trùng và các interlock firmware trước khi thay đổi
goal hoặc tăng giới hạn motor.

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

Đây là bài thử có giám sát, không phải đường chạy thật. Chạy thật dùng `navigation.launch.py`
(qua `start_web_nav.sh`).

Giữ E05 và kiểm tra chấm LiDAR khớp vách. Dừng launch E06.1 cùng teleop
và bridge cũ. Đánh dấu A và B cách nhau 0,50 m trên sàn, đặt robot tại A
và căn hướng thẳng đến B. Chừa trống ít nhất 0,5 m phía sau vì xe lùi 0,30 m khi kẹt. Người giám sát đứng cạnh công tắc ngắt nguồn motor.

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

`drive_mode` mặc định là `mecanum` (MPPI `Omni`), truyền `drive_mode:=diff_drive` để
khóa trục ngang; script thử tự đọc chế độ từ bridge. Profile mặc định
`drive_profile:=pwm45` (`vx_max=0.27`, `vy_max=0.15`, `wz_max=0.35`): bridge bù dead-zone đẩy lệnh tiến sang `0.45 m/s`
(~`126/255` PWM) khi `vx >= 0.04 m/s`, đồng thời giữ giới hạn xoay thấp `<= 0.35 rad/s`.
Lệnh đi qua smoother, Collision Monitor rồi mới tới bridge. Khi không đi được 5 cm trong
8 giây, xe thoát kẹt như khi chạy thật (lùi 0,30 m trước); báo cáo ghi số lần ở `recoveries`.
Launch tự mở camera cho AI. Nếu E05 đã mở camera, thêm `use_camera:=false`. Nếu muốn chạy thử profile không bù dead-zone (`<= 0.10 m/s`),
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

`drive_mode` mặc định là `mecanum`, đầu xe theo đường và đi ngang khi gần đích hoặc cần né; thêm
`drive_mode:=diff_drive` để khóa trục ngang. AI dự báo người bật mặc định và launch tự mở camera,
trừ khi `use_depth_costmap:=true` (E05 đã mở). Nếu E05 mở camera vì lý do khác, thêm `use_camera:=false`. Launch mở `planner_server`, `controller_server` (MPPI), `velocity_smoother`,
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

## E08.6C.4 — Adaptive LiDAR odometry offline

D0 dùng point-to-line ICP SE(2) với prior Wheel/IMU. D1 thêm giảm trọng số
LiDAR theo các hướng thiếu thông tin. D2 thêm VO RGB-D đã qua quality gate
vào prior tịnh tiến. D2 dùng các bản tin VO còn hiệu lực theo timestamp scan.
Nếu VO mất hiệu lực, frontend dùng prior Wheel/IMU và tiếp tục ghi covariance.
D0–D2 mặc định lọc scan 0,12–8 m.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=85
BAG="$HOME/bags/e086a_semi_outdoor_20261206_100857"
OUT="$HOME/offline_slam_runs"
for mode in d0 d1 d2; do
  ros2 run dynamuhsim_navigation run_offline_slam_eval.py \
    --bag "$BAG" --odom-mode "$mode" --run-name "e086c4_$mode" --out-root "$OUT" --rate 1.0
done
ros2 run dynamuhsim_navigation evaluate_slam_runs.py \
  "$OUT/e086c4_d0" "$OUT/e086c4_d1" "$OUT/e086c4_d2" --json-out "$OUT/e086c4_comparison.json"
```

Frontend phát `/odometry/adaptive` và TF `odom → base_footprint`. EKF chỉ
cấp `/odometry/adaptive_prior`. Backend nhận `/scan_adaptive` sau khi frontend
phát TF theo stamp gốc và chạy scan matching của SLAM Toolbox trên cùng LiDAR.
Tham số frontend nằm trong `config/adaptive_odometry.yaml`; runner nhận
`--adaptive-params` để chỉ định một cấu hình thử nghiệm.

`adaptive_odometry.csv` lưu pose, covariance, phổ trị riêng, hướng và trạng
thái từng scan. Hướng riêng thuộc hệ trục keyframe có yaw tại cột
`reference_yaw` và dùng tọa độ chuẩn hóa `[x, y, yaw_scale_m × yaw]`.
`adaptive_stats.json` lưu số lần fallback và nguồn prior. D2 lưu thêm
`rgbd_sync_stats.json` và `vo_replay_stats.json`. Các chỉ số map và
scan-to-map mô tả độ nhất quán nội bộ. Khoảng cách đầu–cuối chỉ đo sai số
quay về điểm đầu khi lộ trình thực tế quay lại đúng vị trí.

### Kết quả replay ngày 06/12/2026

Bag chính `e086a_semi_outdoor_20261206_100857`, LiDAR 8 m, SLAM Toolbox sync.
V2 và V3 lấy từ các lần chạy đã lưu.

| Mode | Replay | DupFrac | RMS tường | Độ dày tường P90 | Chênh đầu–cuối trong map |
|---|---:|---:|---:|---:|---:|
| V2 | 1,5× | 7,69% | 7,03 cm | 12,73 cm | 1,285 m |
| V3 | 1,0× | 1,27% | 6,77 cm | 9,27 cm | 1,303 m |
| D0 | 1,0× | 1,28% | 6,75 cm | 9,46 cm | 1,187 m |
| D1 | 1,0× | 1,27% | 6,61 cm | 6,53 cm | 1,143 m |
| D2 | 1,0× | 1,28% | 7,02 cm | 9,47 cm | 1,161 m |

D1 cho độ dày tường P90 thấp nhất và được chọn để kiểm chứng trên bag hành lang
độc lập. D2 nhận 323 bản tin odometry RGB-D, gate duyệt 29 và frontend dùng VO
trong 62/4.071 khoảng giữa hai scan. Mức phủ VO này giới hạn kết luận về lợi ích
của RGB-D trong phép so sánh. Các lượt replay có thời gian chạy chồng nhau, nên số
đo CPU/RAM và độ trễ phản ánh tải lúc thử nghiệm.

Trên bag độc lập `school_corridor_roundtrip`, D1 giữ nguyên tham số và xử lý
đủ 2.905 scan. Có 3,51% scan đo được ít nhất một hướng observability dưới
0,5. DupFrac là 3,70%, độ dày tường P90 là 6,95 cm. Quỹ đạo ước lượng quay gần
180° rồi đi dọc hành lang. Chênh đầu–cuối của frontend là 20,58 m và cần mốc
vị trí độc lập để xác định sai số quay về điểm đầu.

Bag `school_corridor_static` có lệnh vận tốc và encoder xác nhận trạng thái
đứng yên. Frontend D1 xử lý đủ 795 scan và chênh đầu–cuối 11,68 cm, yaw
0,14°. Đây là sai lệch cần tính đến khi dùng frontend làm odometry cục bộ.

## E08.6E — Keepout và traversability

**E.1.** Truyền `keepout_mask:=/đường/dẫn/mask.yaml` cho
`navigation.launch.py` để nạp cùng một Keepout Filter vào global và local
costmap. Mask phải được khảo sát theo frame `map` của bản đồ đang dùng. Với
`negate: 0`, pixel đen là vùng cấm và pixel trắng cho phép lớp costmap hiện
hành quyết định. Tệp dùng ảnh đen/trắng đục, chế độ `trinary`, gốc không xoay.
Tính biên dành cho footprint và sai số định vị khi khảo sát mask. Lượt thử
Nav2 trong miền cô lập dùng một map giả lập và xác nhận ô mask có giá trị
100 ở cả hai costmap, còn ô đối chứng vẫn là 0.

**E.2–E.4.** `enable_ground_grid:=true` bật thêm hai lưới cục bộ ở
`base_footprint` trong node RGB-D E08.2. `/traversability/local_grid`
dùng `0` cho mặt sàn có mẫu hỗ trợ, `100` cho vật cản hoặc vùng có bằng chứng
mép hụt, và `-1` cho vùng thiếu thông tin. `/traversability/edge_evidence`
chỉ đánh dấu bằng chứng mép hụt. Chứng cứ sàn dùng kết quả RANSAC mới của
chính frame đó. Mép hụt yêu cầu mẫu depth đo được thấp hơn mặt sàn ít nhất
10 cm, mặt sàn phía gần và một cụm bằng chứng qua các góc nhìn liền nhau.
Các điểm thấp còn phải tạo thành một mảng hai chiều có độ cao nhất quán.
Điều kiện này loại nhiều phản xạ dạng dải gần chân tường trên sàn bóng.
Vùng mất depth giữ nhãn Unknown. Vị trí được đánh dấu là phần chưa biết nằm
giữa sàn phía gần đã đo và giao điểm tia với mặt sàn, nên có sai số theo ô
lưới và khoảng trống giữa các mẫu.

```bash
ros2 run dynamuhsim_navigation evaluate_traversability_bag.py \
  --bag "$HOME/bags/school_corridor_roundtrip" \
  --out /tmp/e086e-roundtrip.json --samples 30 --domain 97
```

Runner đọc depth, nội chuẩn và TF tĩnh từ bag. Runner dùng miền DDS và
topic riêng, kể cả TF, đồng thời tắt lịch sử lọc vật cản nhiều frame vì các mẫu được chọn cách xa nhau
trong thời gian ghi. E.4 chỉ được thử với hình học mô phỏng hoặc nơi đã có
biện pháp ngăn rơi vật lý. Camera hướng trước chỉ bao phủ phần sàn trong
trường nhìn của nó.

### E.5 — Lớp traversability cho Nav2

Thêm `use_traversability_costmap:=true` vào lệnh `navigation.launch.py`
để bật hai lưới RGB-D cùng VoxelLayer và TraversabilityLayer. Tùy chọn
mặc định tắt. Local costmap ghép Static, Obstacle, Voxel, Traversability
và Inflation theo thứ tự này. MPPI Omni đọc local costmap qua CostCritic.
Keepout Filter được áp dụng sau các layer khi có `keepout_mask`. Với E.5,
launch mã hóa vùng ngoài biên cấm thành giá trị trung tính cho filter
để giữ nguyên ô SLAM Unknown ở những vị trí đó.

Plugin ghép hai lưới có cùng timestamp, frame và hình học. Các ô nguy hiểm
được chiếu vào frame `odom` bằng TF tại thời điểm đo.

| Dữ liệu từ camera | Chi phí bổ sung |
| --- | --- |
| Sàn có bằng chứng hoặc vùng Unknown | Không ghi vào costmap |
| Vật cản đo được | Lethal (254) |
| Nghi ngờ mép hụt | Chi phí 220 trên vùng costmap đã biết theo mặc định |

Chi phí chỉ tăng. Ô Unknown của bản đồ giữ nguyên khi nhận nhãn sàn,
Unknown hoặc mép hụt nghi ngờ. Bằng chứng lethal có thể đánh dấu cả ô
Unknown. Khi cặp lưới quá `max_age` (mặc định 0,6 s), hoặc lưới mới không
còn đánh dấu nguy hiểm, Nav2 tính lại vùng ảnh hưởng từ các lớp còn lại.
Việc hết hạn chỉ loại bỏ bằng chứng của lớp traversability. Mức phạt mềm
của CostCritic phụ thuộc vào thiết lập khoảng cách tới đích của MPPI.

Các tham số nằm trong `config/traversability_costmap.yaml`.
`suspected_edge_cost` nhận giá trị từ 1 đến 252 cho phạt mềm hoặc 254
cho đánh dấu lethal. E.6 phụ trách quyết định giới hạn chuyển động khi
thiếu quan sát. Thử mép hụt với mô hình giả lập hoặc biện pháp ngăn rơi vật lý.

### Kết quả offline E.1–E.4

| Dữ liệu | Frame xử lý | Frame có cờ mép hụt |
| --- | ---: | ---: |
| Mô hình sàn phẳng | 8 | 0 |
| Mô hình sàn mất depth | 8 | 0 |
| Mô hình bậc hụt 20 cm | 8 | 8 |
| `school_corridor_static` | 24 | 4 |
| `school_corridor_forward` | 24 | 4 |
| `school_corridor_roundtrip` | 24 | 2 |

Mô hình đặt mép tại 1,00 m và lưới đánh dấu tâm ô tại 1,05 m. Trên bag
đứng yên, kiểm tra mảng thấp giảm số ô ứng viên từ 201 xuống 9 qua 24
frame. Các bag trường học thiếu nhãn mép thực địa nên số cờ còn lại
chỉ là ứng viên cần đối chiếu. Kết quả này dành cho đánh giá offline.

Build ROS 2 Jazzy thành công và 47 test pass với binary RGB-D đã cập nhật.

### E.6 — Traversability Safety Supervisor

Thêm `use_traversability_safety:=true` vào `navigation.launch.py` để bật
supervisor trong bộ điều phối lệnh cục bộ. E.6 tự bật pipeline RGB-D và
hoạt động độc lập với lớp costmap E.5. Các quyền phát lệnh vận tốc và cấp
lease Nav2 vẫn mặc định tắt. Launch từ chối kết hợp E.6 với
`external_command_owner:=true` vì đường lệnh Website có bộ phát base riêng.

Luồng lệnh đi từ MPPI qua Velocity Smoother, phần định dạng của bridge,
Supervisor và Collision Monitor. Bridge xác nhận timestamp của phản hồi
Collision Monitor rồi đưa lệnh tới base. Vận tốc trả về phải cùng hướng
chuyển động SE(2) và chỉ được giữ nguyên, giảm theo cùng tỷ lệ hoặc về 0.
Mất phản hồi hợp lệ khiến đầu ra về 0. Các topic trung gian là
`/traversability/velocity_limit` và `/traversability/collision_checked`.

Supervisor chiếu lưới tại thời điểm đo bằng odometry và kiểm tra diện tích
footprint quét qua trên cả quỹ đạo yêu cầu và chuyển động đang đo. Tầm dự
báo ban đầu là 0,8 s. Bằng chứng nguy hiểm được giữ trong frame odom tối đa
1,0 s, kể cả khi lưới mới báo Unknown. Chứng cứ sàn hợp lệ lấy từ cặp lưới
mới nhất và hết hạn sau 0,6 s. Trạng thái được công bố tại
`/traversability/safety_diagnostics`.

| Trạng thái | Đầu ra vận tốc |
| --- | --- |
| `SAFE` | Chuyển lệnh yêu cầu tới Collision Monitor |
| `CAUTION` | Giảm đồng thời ba thành phần xuống 25% khi cho phép đi chậm vào vùng Unknown |
| `EDGE_DETECTED` | Dừng nếu footprint quét vào vùng mép hụt hoặc vật cản |
| `GROUND_UNKNOWN` | Dừng nếu footprint sắp chiếm vùng sàn chưa được xác nhận |
| `SENSOR_LOST` | Dừng nếu scan, cặp lưới RGB-D hoặc chẩn đoán camera không còn hợp lệ |
| `ODOMETRY_LOST` | Dừng nếu odometry mất, quá hạn hoặc báo mất tracking |

`traversability_strict:=true` là mặc định. Vùng mù sát thân, bên hông và
phía sau D435i có thể khiến chế độ này giữ robot đứng yên. Chế độ
`traversability_strict:=false` cho phép `CAUTION` và dành cho khu vực đã
được bảo vệ vật lý. Tầm dự báo, giới hạn độ tuổi và tỷ lệ giảm tốc là các
tham số ban đầu cần kiểm chứng trên robot. Biện pháp ngăn rơi vật lý vẫn
cần thiết khi thử gần mép hụt.
