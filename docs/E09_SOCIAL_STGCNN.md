# E09 LiDAR Tracker + Social-STGCNN cho Jetson Orin Nano

Nhánh `codex/e09-lidar-stgcnn-mppi` tách từ `feat/e09-dynamic-perception` tại
`41a5a3e`. Repo chứa cả [trọng số ONNX](../ros2/mecanum_social_grid/model/stgcnn.onnx)
và [critic C++](../ros2/mecanum_social_grid/src/critic.cpp). Jetson không cần repo AI,
dataset, PyTorch hoặc engine YOLO. E09 giữ ID, mạng nhận lịch sử XY và dự đoán
1,2 giây tới. MPPI cộng chi phí tại từng thời điểm trên mỗi quỹ đạo ứng viên.

## 1. Lấy mã và build một lần

Trên máy phát triển, đứng trong repo phần cứng và đẩy nhánh khi đã sẵn sàng.

```bash
git push -u origin codex/e09-lidar-stgcnn-mppi
```

Trên Jetson, dừng các phiên navigation cũ. Mở terminal mới trong đúng môi trường
đang chạy ROS 2 Jazzy của đội, kể cả khi đó là container. Ví dụ dưới đây giả định
repo nằm trong thư mục home. Giữ nguyên vị trí checkout đã dùng để build workspace.

```bash
cd ~/DynamuhSim-Hardware
git fetch origin
git switch codex/e09-lidar-stgcnn-mppi
git pull --ff-only
bash setup_social.sh
```

[Script cài đặt](../setup_social.sh) dùng Python hệ thống của Jazzy, tạo venv
`~/.local/share/dynamuhsim/stgcnn-venv`, cài wheel qua pip và build tuần tự
7 package từ `ros2/` vào `~/dynamuhsim_ros2_ws` như [start_web_nav.sh](../start_web_nav.sh).
Cần mạng lần đầu để tải wheel. Không cần kích hoạt venv. Dùng bản ROS đã có
các phụ thuộc E09, Nav2, PCL, OpenCV và colcon. Nếu thiếu gói tương ứng trên
Ubuntu 24.04, có thể cài trong chính môi trường Jazzy bằng lệnh sau.

```bash
sudo apt update
sudo apt install python3-venv python3-colcon-common-extensions libopencv-dev \
  ros-jazzy-pcl-ros ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller \
  ros-jazzy-ament-cmake-gtest
```

Không dùng plugin Jazzy trong tiến trình Humble. Khi không có đủ thư viện và
header CUDA/TensorRT thì CMake vẫn build tracker LiDAR, bỏ qua executable RGB-D
`human_detector_node`. Khi có đủ, executable RGB-D vẫn được build như trước.
Launch social chỉ khởi chạy tracker LiDAR và node dự đoán.

Kết thúc cần thấy `Social-STGCNN self-test OK`. Script kiểm tra lưới C++, lịch sử ID,
YAML thực tế của navigation, SHA-256, kết quả ONNX tham chiếu và p95 của 50 lượt
sau 5 lượt làm nóng ở mỗi cỡ cảnh. Đây là phép đo cục bộ từ lịch sử có sẵn tới
bản tin lưới, chưa tính LiDAR, E09, truyền ROS hay MPPI. Chạy lại riêng bằng lệnh sau.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 run mecanum_social_grid social_stgcnn --self-test
```

## 2. Kiểm tra trên robot đứng yên

Giữ đầu ra động cơ tắt, không cấp quyền Auto, không gửi goal. Chỉ chọn **một**
trong hai cách dưới đây. `shadow` cách ly chi phí AI khỏi controller. Các thành
phần navigation và Website khác vẫn vận hành theo cấu hình cũ.

**A. Đang dùng Website và chưa khởi chạy stack.** Trong thư mục repo, mở terminal A.
Lệnh dùng map mặc định, các workspace driver và command owner của Website như cũ.
Cờ cuối tắt camera cho lần thử thuần LiDAR. Bỏ cờ này nếu Website cần video.

```bash
bash start_web_nav.sh social_mode:=shadow use_camera:=false
```

**B. Đã có /scan và TF.** Mở terminal A, chỉ chạy E09 và dự đoán. Không cần Nav2,
map hoặc Website. Nếu đã có đúng một publisher trên `/perception/tracked_objects`,
thêm `start_social_tracker:=false` ở cuối lệnh launch. Cờ này cũng có hiệu lực ở cách A.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 launch mecanum_social_grid social_lidar.launch.py
```

**Terminal B** dùng cùng ROS_DOMAIN_ID và cùng môi trường với terminal A.
Cho một người đi ngang tầm nhìn ở khoảng 1,5–1,7 m, giữ chuyển động liên tục
vài giây rồi đổi hướng. Đứng yên suốt lượt có thể cho 0 dự đoán hợp lệ.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 run mecanum_social_grid social_check.py --mode shadow --seconds 20
```

Cần thấy `observed: true`, `controller_subscribed: false`, mỗi topic trong
`publishers` có đúng một nguồn, `moving_forecasts > 0`, `nonempty > 0` và
`stale_or_invalid = 0`. `age_p95_ms` tính từ stamp giữa lần quét tới máy kiểm tra.
`compute_p95_ms` tính phần xử lý sau khi có TF tới khi gửi lưới. `peak_rss_mib`
là đỉnh RAM của tiến trình Python, chưa gồm Nav2, E09 và driver. Chạy công cụ trên
chính Jetson để tránh đưa trễ mạng và lệch đồng hồ vào kết quả. Kiểm tra thêm
`tegrastats --interval 1000` ở terminal khác khi chạy cả stack nếu có tiện ích này.

## 3. Nối vào MPPI

Dừng phiên shadow bằng Ctrl+C và chờ các node thoát. Nếu đã tự chạy driver ở cách B,
dừng các driver trùng trước khi dùng script Website. Từ thư mục repo, chạy lệnh sau.

```bash
bash start_web_nav.sh social_mode:=mppi social_weight:=6.0 use_camera:=false
```

Nếu cần chỉ định map, đặt đường dẫn trước các cờ, ví dụ
`bash start_web_nav.sh "$HOME/maps/school_integrated_01.yaml" social_mode:=mppi`.
Nếu dùng trực tiếp `navigation.launch.py`, thêm `social_mode:=mppi` vào lệnh quen
thuộc. Giữ nguyên cách chọn odom, map và quản lý quyền điều khiển của đội.

Trong terminal B đã source, kiểm lại khi robot vẫn đứng yên và có người đi ngang.

```bash
ros2 param get /controller_server FollowPath.critics
ros2 param get /controller_server FollowPath.SocialGridCritic.cost_weight
ros2 run mecanum_social_grid social_check.py --mode mppi --seconds 20
```

Tìm `SocialGridCritic` trong danh sách và `controller_subscribed: true`.
`observed` chỉ xác nhận luồng dữ liệu. Khi controller đang thực thi FollowPath và
các quỹ đạo nhận chi phí khác nhau, log `SocialGridCritic active, weighted spread`
xuất hiện một lần. Chưa gửi goal thì có thể chưa thấy log này.

- Giá trị 6,0 là cấu hình thử của dự án. So sánh với `social_weight:=0.0` để giữ
  cùng tải AI và tắt đóng góp chi phí. Khởi động lại launch khi đổi trọng số.
- Quay lại cấu hình ban đầu bằng Ctrl+C rồi `bash start_web_nav.sh social_mode:=off`.
  Đây cũng là mặc định khi bỏ cờ. Launch chỉ sửa bản YAML tạm khi chọn `mppi`.
- Chưa có bằng chứng tăng độ mượt trên robot thật. Trước khi thử có truyền động,
  kiểm tra TF, định vị, Collision Monitor, giới hạn vận tốc, quyền Website và
  dừng khẩn cấp theo [quy trình điều khiển của đội](website_ros_integration.md).
  Kiểm tra với vật thử mềm trong khu vực trống có giám sát trước khi có người.
  Giữ cùng đường, vận tốc và điều kiện cắt ngang khi so sánh. Ghi thời gian hoàn
  thành, khoảng cách gần nhất, số lần dừng và độ giật lệnh sau bộ làm mượt.

## 4. Luồng dữ liệu và chẩn đoán

| Topic | Dữ liệu cần thấy |
|---|---|
| `/scan` | C1 xuất LaserScan. Dùng [cấu hình deskew của E09](../ros2/dynamuhsim_perception/config/dynamic_perception.yaml) |
| `/perception/tracked_objects` | E09 C++ xuất TrackedObjectArray trong odom, ID duy nhất, có nhãn DYNAMIC |
| `/shadow/grid` hoặc `/social/grid` | TimedGrid chi phí 0–100, QoS best effort, chỉ topic thứ hai dùng cho MPPI |
| `/social/occupancy` | TimedGrid nhị phân 0/100, bán kính 0,30 m, phát khi có subscriber |
| `/social/tracks` | JSON chứa ID, 8 điểm đầu vào, 12 điểm dự báo, số track đang tích lũy, tuổi dữ liệu và thời gian tính |
| `/social/paths` | MarkerArray trong RViz, Fixed Frame `odom`. Quá khứ, dự báo và vùng tại 0 / 0,6 / 1,2 s |
| `/social/slice` | RViz Map, Durability Volatile, chi phí mềm tại +0,6 s. Không dùng làm bản đồ vật cản tĩnh |

```bash
ros2 topic hz /scan
ros2 topic info /perception/tracked_objects -v
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /social/tracks --once
ros2 topic info /social/grid -v
```

Các lệnh theo dõi liên tục dừng bằng Ctrl+C. Nếu lưới trống, xem `candidates`,
`warming`, `limited`, `rejected`, TF và số publisher trước khi tăng trọng số.

- Dùng tối đa 12 ID gần nhất thỏa CONFIRMED, DYNAMIC và `missed=0`. Người đứng
  yên, người bị che hoặc bị gộp vào tường có thể vắng mặt. Tracker LiDAR
  phân loại chuyển động theo hình học, nên xe đẩy cũng có thể được dự báo như người.
- XY đã nằm trong odom. TF tại stamp của E09 chỉ đặt tâm lưới. Nội suy 8 mốc
  10 Hz trong 0,7 s. Thiếu lịch sử thì giữ vị trí hiện tại. Khoảng trống lớn hơn
  0,20 s hoặc nhảy xa hơn `0,09 + 3 × Δt` mét làm khởi tạo lại lịch sử.
  Khi độ dài đường chéo hộp bao lịch sử dưới 8 cm, lưới giữ vị trí hiện tại.
- Lưới 6 × 6 m có 120 × 120 ô cách 5 cm, 13 lát từ 0 tới +1,2 s. Tại mỗi ô,
  lấy giá trị lớn nhất của các hàm Gaussian quanh tâm dự đoán, σ = 0,45 m.
  Đây là chi phí mềm. Ô 0 không chứng minh không gian trống.
- MPPI chấm tại tuổi lưới cộng thời gian của từng bước 50 ms, nội suy không gian
  và thời gian. Chỉ các bước tới 1,2 s được cộng chi phí, tối đa 24/35 bước.
  Critic bỏ qua dữ liệu thiếu, sai frame, sai định dạng, ở tương lai hoặc quá
  250 ms. Khi đó Nav2 vẫn dùng các critic cơ sở. **Mất AI không tự phanh robot.**
- [Cấu hình gốc](../ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml) cho MPPI
  đề xuất chuyển động ngang nhưng giới hạn Y của velocity_smoother đều bằng 0.
  Nhánh này giữ các giới hạn đó. Không kỳ vọng robot né ngang.
- [Kích thước trong repo](../ros2/dynamuhsim_description/config/dimensions.yaml) đặt
  laser 24 cm, camera 17 cm. Số đo người vận hành cung cấp là 23 cm và 21 cm.
  Chưa sửa TF. Cần đối chiếu tâm quang học, mặt quét, độ nghiêng và mốc sàn
  trước khi hiệu chỉnh. Dự báo này chỉ lấy XY từ LiDAR.

## 5. Nguồn model và kết quả đã kiểm

Kiến trúc [Social-STGCNN của Mohamed và cộng sự, CVPR 2020](https://github.com/abduallahmohamed/Social-STGCNN)
dùng [mã tác giả đã chốt phiên bản](https://github.com/abduallahmohamed/Social-STGCNN/blob/ebd57aaf34d84763825d05cf9d4eff738d8c96bb/model.py)
và [giấy phép MIT](../ros2/mecanum_social_grid/model/LICENSE-Social-STGCNN).
Trọng số riêng của dự án từ `mecanum-social-nav` tại `2c64b00`,
`social_mppi/weights/stgcnn.onnx`, log `docs/social_mppi/training.json`.
7.668 tham số, 36.332 byte, epoch 54. SHA-256 được kiểm tra trước khi chạy.

```text
365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced
```

Full52 dùng XY 10 Hz chuyển từ marker của [THÖR-MAGNI v2.0](https://zenodo.org/records/13865754)
của Tim Schreiter, Tiago Rodrigues de Almeida, Yufei Zhu, Eduardo Gutierrez Maestro
và Andrey Rudenko, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
Dùng cả 52 phiên, chia 32 train / 10 validation / 10 test với 286.196 / 61.120 /
61.077 cửa sổ hợp lệ. Mạng học tọa độ chuyển động, chưa được kiểm định với sai
số phát hiện trên C1 gắn 23 cm. Một người đơn lẻ không cung cấp tương tác giữa
nhiều người. Lưới, ngưỡng và critic thuộc phần tích hợp của dự án.

**Máy phát triển x86-64, ROS 2 Jazzy, cảm biến giả lập.** Đối chiếu 64 cảnh
có 1, 4, 8, 12 ID với repo AI, đầu ra dự báo, lưới và mặt nạ khớp từng giá trị.
Một lượt shadow với scan khoảng 10 Hz ghi 75 lưới hợp lệ, 34 khung có dự báo
chuyển động, không ghi nhận lưới trễ tại máy kiểm tra. Một lượt riêng dùng
FollowPath, E09, MPPI, smoother và Collision Monitor thật trên mô phỏng động học
đã về đích với mã lỗi 0, 42 khung dự báo chuyển động, chênh lệch chi phí có
trọng số 0,133281. Node dự báo có p95 xử lý 3,72 ms và đỉnh RSS 94,77 MiB trong
lượt đó. Các số này không dự báo hiệu suất Orin Nano. Chạy mục 2 và 3 để đo máy đích.
