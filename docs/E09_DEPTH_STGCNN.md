# D435i Depth + Social-STGCNN cho E09

Nhánh `codex/e09-depth-stgcnn-mppi` tách trực tiếp từ `feat/e09-dynamic-perception`
tại `41a5a3e`. [Node dự báo](../ros2/mecanum_social_grid/scripts/stgcnn_node.py)
dùng ảnh depth đã chỉnh hình học và CameraInfo cùng camera. Ảnh chỉ thấy phần
dưới cơ thể vẫn có thể tạo quỹ đạo. Phân cụm theo hình học cũng có thể bắt ghế,
xe đẩy hoặc các vật có kích thước tương tự. Hãy kiểm tra bằng ảnh và ID thực tế.

## Lấy mã và cài đặt

Từ thư mục gốc repo phần cứng trên máy phát triển, đẩy nhánh khi sẵn sàng.

```bash
git push -u origin codex/e09-depth-stgcnn-mppi
```

Trên Jetson, dừng phiên navigation cũ. Mở terminal mới trong môi trường ROS 2
Jazzy của đội và vào thư mục checkout `DynamuhSim-Hardware` hiện có.

```bash
git fetch origin
git switch codex/e09-depth-stgcnn-mppi
git pull --ff-only
bash setup_social.sh
```

[Script cài đặt](../setup_social.sh) dùng Python 3.12 hệ thống, tạo môi trường
`~/.local/share/dynamuhsim/stgcnn-venv` và cài [các thư viện CPU](../ros2/mecanum_social_grid/model/requirements.txt)
bằng pip. Cần mạng để tải wheel lần đầu. Repo đã chứa [model ONNX Full52](../ros2/mecanum_social_grid/model/stgcnn.onnx)
và [plugin MPPI](../ros2/mecanum_social_grid/src/critic.cpp). Không cần checkout
repo AI, tải dataset, cài PyTorch, tạo engine TensorRT hay chạy YOLO.

Script build tuần tự các package đến `dynamuhsim_navigation` trong
`~/dynamuhsim_ros2_ws`, cùng workspace mà [start_web_nav.sh](../start_web_nav.sh)
nạp. Giữ nguyên vị trí repo sau khi build vì dùng symlink. Hai package perception
E09 độc lập với đường depth này. Không cần chạy `dynamic_perception.launch.py`.
Khi chuyển giữa các nhánh dùng cùng tên package `mecanum_social_grid`, dừng
phiên cũ, chạy lại setup và mở terminal mới trước khi tiếp tục.

Nếu ESP32 báo `PROBE_NACK_ADDR`, xem [cách kiểm tra và nạp bản sửa IMU](microros_jetson.md#kiểm-tra-bản-sửa-e09-khi-thấy-probe22).
`setup_social.sh` chỉ cài các gói trên Jetson. Firmware trên ESP32 giữ nguyên.

Dùng các driver và phụ thuộc E09 đã cài. Nếu thiếu công cụ build hoặc PCL
trong môi trường Jazzy Ubuntu 24.04, bổ sung các gói tương ứng.

```bash
sudo apt update
sudo apt install python3-venv python3-colcon-common-extensions libpcl-dev \
  ros-jazzy-pcl-ros ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller
```

Chờ dòng `Social-STGCNN self-test OK`. Setup kiểm tra C++, đầu vào depth tổng hợp,
tracking, cấu hình launch, mã kiểm tra SHA-256 và đầu ra ONNX. P95 in ở bước cuối
chỉ tính từ lịch sử XY đã có tới lưới. Script không khởi động robot.

## Đo trên robot đứng yên

Giữ truyền động vô hiệu hóa, không cấp quyền Auto và không gửi goal. Chế độ
`shadow` cách ly lưới dự báo khỏi MPPI. Các thành phần Website và quyền điều
khiển hiện có vẫn hoạt động theo cấu hình của đội.

**Terminal A** chọn một trong hai cách chạy.

- Nếu chưa chạy stack và vẫn dùng Website, từ thư mục repo chạy lệnh dưới.
  Script dùng các workspace driver, map và keepout hiện có. Có thể đặt đường
  dẫn map ngay sau tên script.

```bash
bash start_web_nav.sh social_mode:=shadow
```

- Nếu đã có driver D435i và TF từ `odom` tới `base_footprint` và frame quang học,
  chỉ khởi chạy node dự báo. Cách này không khởi động driver, Nav2 hay bridge.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 launch mecanum_social_grid social_depth.launch.py
```

**Terminal B** dùng cùng ROS_DOMAIN_ID. Đợi camera và odometry ổn định vài giây.
Cho một người đi ngang ở 1,5 m, 1,6 m và 1,7 m. Giữ người trong trường nhìn
ít nhất 0,7 giây mỗi lượt. Thử thêm lúc đứng yên, đổi hướng, đi gần tường
và khi không có người để xem vật nào bị nhận nhầm.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 run mecanum_social_grid social_check.py --mode shadow --seconds 30
```

| Kết quả | Cách đọc |
|---|---|
| `observed` | Mong đợi `true` khi có người đi ngang. Kiểm tra nguồn phát duy nhất, lưới có chi phí và có dự báo chuyển động. |
| `controller_subscribed` | `false` ở shadow, `true` khi ghép MPPI. |
| `moving_frames_by_id` | Số khung có dự báo chuyển động theo ID. Đối chiếu với số người và số lần ra khỏi trường nhìn. |
| `age_p95_ms`, `compute_p95_ms` | Tuổi lưới phía nhận tính từ stamp ảnh và thời gian xử lý tại node sau khi có TF. |
| `grid_expirations`, `continuous_after_first_grid` | Mong đợi 0 và `true`. Nếu lưới cũ hết hạn trước khi có lưới mới, MPPI có lúc chỉ dùng các critic gốc. Xem thêm `max_between_grids_ms` và `stale_or_invalid`. |
| `camera_height_tf_m` | Cao độ frame quang học so với `base_footprint` theo TF. Cần so với số đo thật. |

Khi có màn hình, xem [cấu hình RViz](../ros2/mecanum_social_grid/rviz/social_depth.rviz)
ở terminal đã source. Lớp Image cho biết phần cơ thể còn nằm trong ảnh. Marker
hiển thị ID, lịch sử, đường dự báo và vùng chiếm chỗ. Lớp Map hiển thị chi phí
tại +0,6 giây. Có thể tắt RViz khi đo tải Jetson.

```bash
rviz2 -d "$(ros2 pkg prefix --share mecanum_social_grid)/rviz/social_depth.rviz"
```

## Ghép chi phí dự báo vào MPPI

Dừng phiên shadow bằng Ctrl+C. Tránh chạy hai driver camera hoặc hai node dự
báo. Trong thư mục repo, dùng lại các đối số map và các lớp bảo vệ của đội.

```bash
bash start_web_nav.sh social_mode:=mppi social_weight:=6.0
```

Vẫn giữ robot đứng yên. Ở terminal B đã source, kiểm tra controller và cho
người đi ngang một lần nữa.

```bash
ros2 param get /controller_server FollowPath.critics
ros2 param get /controller_server FollowPath.SocialGridCritic.cost_weight
ros2 run mecanum_social_grid social_check.py --mode mppi --seconds 30
```

Tìm `SocialGridCritic`, trọng số 6,0 và `controller_subscribed` bằng `true`.
Khi thực thi FollowPath, log `SocialGridCritic active, weighted spread` xuất
hiện lần đầu có chênh lệch điểm giữa các quỹ đạo. Có thể chưa có log khi đứng yên.
Trọng số 6,0 dùng để thử nghiệm. Đặt `social_weight:=0.0` cho lượt đối chứng
giữ tải AI. Khởi động lại với `bash start_web_nav.sh social_mode:=off` để quay về
mặc định. Không cần sửa YAML gốc.

Với [navigation.launch.py](../ros2/dynamuhsim_navigation/launch/navigation.launch.py)
trực tiếp, thêm cùng các cờ vào lệnh hiện dùng. Cả shadow và mppi mặc định bật
camera. Với driver đang chạy ngoài, đặt `use_camera:=false` khi không bật
depth costmap, traversability hoặc visual odometry. Những tính năng này vẫn có
thể tự mở driver theo logic E09. Bật social riêng không thay đổi các cờ đó.

## Kiểm tra khi thiếu dự báo

```bash
ros2 topic info -v /camera/camera/depth/image_rect_raw
ros2 topic info -v /camera/camera/depth/camera_info
ros2 run tf2_ros tf2_echo base_footprint camera_depth_optical_frame
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /social/tracks --once
```

Dừng từng lệnh `tf2_echo` bằng Ctrl+C. Dùng frame thực trong header nếu khác.
Cần ảnh rectified cùng frame và kích thước với CameraInfo. [Cấu hình E09](../ros2/dynamuhsim_bringup/config/d435i.yaml)
đặt Z16 640×480 ở 15 FPS. Node đọc `16UC1` theo mm và `32FC1` theo m. Không
cần align sang màu. Node tự chọn RELIABLE nếu nguồn ảnh hỗ trợ và tiếp nhận
BEST_EFFORT khi nguồn chỉ cung cấp chế độ này. Nếu lưới bị ngắt, kiểm tra QoS,
tải CPU, tần số ảnh, TF đúng thời điểm chụp và đồng hồ. Dùng chính Jetson để đo.

- [Xử lý depth](../ros2/mecanum_social_grid/scripts/depth_geometry.py) chiếu điểm về
  `odom`, lọc dải cao 0,09–1,20 m so với `base_footprint`, phân cụm XY và ghép
  các cụm chân gần nhau. [Tracker](../ros2/mecanum_social_grid/scripts/tracking.py)
  dùng Kalman và Hungarian để nối ID, lấy tối đa 12 cụm gần robot. Chỉ dùng quan
  sát thật để nội suy 8 điểm cách 0,1 giây. Mất quan sát quá 0,20 giây thì bỏ ID.
- Khi chưa đủ lịch sử hoặc độ dịch chuyển dưới 8 cm, lưới giữ vị trí hiện tại.
  [Social-STGCNN](../ros2/mecanum_social_grid/scripts/stgcnn_core.py) sinh 12 vị trí
  tương lai. `/social/tracks` chứa cả dự báo thô và cờ `held`. `/social/paths` và
  `/social/slice` hiển thị kết quả dùng trong lưới. `/social/occupancy` là mặt nạ
  bán kính 0,30 m, chỉ phát khi có subscriber.
- `/shadow/grid` hoặc `/social/grid` chứa 13 lớp 120×120 ô, 5 cm/ô. Critic
  nội suy theo vị trí và tuổi lưới, bỏ qua dữ liệu sai frame hoặc quá 250 ms.
  MPPI giữ 35 bước × 0,05 giây. Chi phí social chỉ áp dụng trong 1,2 giây kể
  từ ảnh, phần còn lại do các critic sẵn có chấm.

## Giới hạn trước khi chạy thật

[dimensions.yaml](../ros2/dynamuhsim_description/config/dimensions.yaml) vẫn đặt
`camera_link` 0,170 m và LiDAR 0,240 m. Kiểm lại tâm quang học và mặt quét với
các số đo 0,210 m và 0,230 m trước khi đổi TF. Không thêm TF tĩnh trùng frame.
[Velocity smoother của E09](../ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml)
vẫn kẹp vận tốc ngang về 0. Cần kiểm chứng gia tốc và phanh ngang trước khi cân
nhắc đổi giới hạn. Các thử nghiệm x86 dùng cảm biến tổng hợp. Chưa xác nhận
độ ổn định ID, tải xử lý hay khả năng tránh người trên robot thật.

Chi phí dự báo không thay thế costmap, Collision Monitor và dừng khẩn cấp.
Node không phát vận tốc. Trước khi cấp quyền điều khiển, kiểm tra quy trình
[Website và CommandOwner](website_ros_integration.md) của đội và thử với vật
mềm trong khu vực trống có giám sát.
