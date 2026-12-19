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
`~/.local/share/dynamuhsim/stgcnn-venv` với `--system-site-packages` để dùng
TensorRT/CUDA sẵn có của JetPack và cài [các thư viện Python](../ros2/mecanum_social_grid/model/requirements.txt)
bằng pip. Cần mạng để tải wheel lần đầu. Repo đã chứa [model ONNX Full52](../ros2/mecanum_social_grid/model/stgcnn.onnx)
và [plugin MPPI](../ros2/mecanum_social_grid/src/critic.cpp). Setup tự build engine
TensorRT GPU FP32 (tối đa 12 track), kiểm tra đầu ra GPU so với CPU rồi build ROS.
Không cần PyTorch, ONNX Runtime GPU wheel, chạy YOLO hay tải dataset.
Build engine có thể mất vài phút; không chạy navigation đồng thời lúc build.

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

## GPU TensorRT và giảm tải CPU

Mặc định tất cả đường chạy (demo độc lập, synthetic, launch social và Website
navigation) dùng `social_backend:=tensorrt`. Bản cũ ép ONNX Runtime
`CPUExecutionProvider`; bản mới dùng TensorRT GPU, pinned host buffers và CUDA
Graph riêng cho từng số track 1–12 để giảm chi phí CPU gửi kernel. Chờ GPU qua
blocking event, tái sử dụng buffer và không thêm người giả để padding.
FP32 giữ đầu ra gần bản tham chiếu; setup kiểm tra sai số với `rtol/atol=2e-4`.

Engine được lưu trong `~/.cache/dynamuhsim/stgcnn/` (hoặc `XDG_CACHE_HOME`),
tên chứa mã model, phiên bản TensorRT và kiến trúc GPU. Runtime chỉ nạp engine,
không build trong callback hay âm thầm fallback CPU. GPU/CUDA/engine không sẵn
sàng sẽ báo lỗi và hướng dẫn chạy lại setup. Có thể chỉ định engine đã build
bằng `DYNAMUHSIM_SOCIAL_ENGINE=/path/stgcnn.engine`; không dùng engine từ nguồn
không tin cậy. Engine không được commit vì phụ thuộc Jetson/TensorRT.

```bash
bash setup_social.sh
bash start_social_demo.sh social_backend:=tensorrt
# Hoặc demo robot di chuyển với goal trong RViz:
bash start_social_demo.sh --navigate drive_mode:=diff_drive social_backend:=tensorrt
```

Log và bảng RViz ghi rõ `backend=tensorrt` / `TensorRT GPU`;
`/social/tracks` (hoặc `/demo/social/tracks`) cũng có `backend: "tensorrt"`.
Chỉ chọn `social_backend:=cpu` khi cần đối chứng; môi trường không có GPU
có thể chạy setup bằng `DYNAMUHSIM_SOCIAL_BACKEND=cpu bash setup_social.sh`.
Gỡ biến môi trường đó hoặc chọn lại `social_backend:=tensorrt` trên Jetson.

OpenCV được giới hạn 1 worker (máy kiểm tra mặc định mở 6 worker), và RViz
demo giới hạn 10 FPS để giảm tranh chấp CPU với Nav2. Depth geometry, tracking,
raster lưới và Nav2 vẫn chạy CPU. Chuyển model sang GPU không đồng nghĩa tổng
tải máy luôn thấp; cần đo cùng camera/goal khi đánh giá tải toàn stack.

Kiểm tra GPU độc lập, không chạy robot, trong terminal đã source ROS:

```bash
~/.local/share/dynamuhsim/stgcnn-venv/bin/python \
  ros2/mecanum_social_grid/test/check_gpu.py
```

Script đối chiếu 1–12 track, đổi kích thước qua lại, người đứng yên, rồi in
latency và **CPU time mỗi suy luận** của cả hai backend. Đây là benchmark
model trên dữ liệu tổng hợp, không phải tổng tải phần cứng khi navigation.
API theo [tài liệu TensorRT 10 của NVIDIA](https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/python-api-docs.html).

Đo trên Jetson sm87, TensorRT 10.16.2.10, ngày 19/12/2026, 100 lượt sau
warm-up, mỗi lượt gồm graph đầu vào + model + đổi đầu ra thành XY:

| Track | CPU time bản ONNX CPU | CPU time bản TensorRT GPU | Giảm CPU time |
|---|---:|---:|---:|
| 1 | 0,300 ms | 0,248 ms | ~18% |
| 4 | 0,342 ms | 0,268 ms | ~22% |
| 12 | 0,442 ms | 0,316 ms | ~28% |

Đầu ra đạt kiểm tra số học cho 1–12 track và thay đổi số track liên tục.
Demo ROS tổng hợp cũng xác nhận `backend=tensorrt`, 2 track × 12 điểm tương
lai và không có publisher motor. Chưa đo tổng CPU của phiên robot di chuyển.

## Demo độc lập không cần Website

[start_social_demo.sh](../start_social_demo.sh) là điểm chạy riêng cho chức năng
mới của dự án: camera depth → tracking → Social-STGCNN → dự báo → chi phí MPPI
→ RViz. Script không gọi Website, backend HTTP hoặc `~/pbl6-web-bridge`.
Script tự source ROS 2 và các overlay đã cài. Mặc định dùng map
`~/maps/corridor_ktx109.yaml`, DiffDrive và mở RViz.

Sau khi cập nhật mã, chạy `bash setup_social.sh` một lần. Dừng phiên robot và
Website bridge cũ bằng Ctrl+C ở các terminal của chúng để tránh trùng driver
và nguồn lệnh. Script không tự kill tiến trình hay gửi goal.

**Một terminal — xem dự báo từ camera thật, motor tắt:**

```bash
cd ~/DynamuhSim-Hardware
bash start_social_demo.sh
```

Script chạy driver/odometry, map/AMCL, Nav2, node AI ở `shadow` và RViz.
Cho người đi ngang trước camera ít nhất 0,7 giây. Quan sát đường xám, chấm xanh,
đường cam và các mốc tương lai. Chưa cần đặt goal để xem AI dự báo.
Mặc định cả `enable_motor_output` và `auto_authorize_nav` đều tắt.

**Demo robot tránh người và nhận goal trực tiếp trong RViz — chọn một:**

```bash
bash start_social_demo.sh --navigate drive_mode:=diff_drive
# Hoặc, sau khi Ctrl+C phiên trên:
bash start_social_demo.sh --navigate drive_mode:=mecanum
```

`--navigate` dùng `external_command_owner:=false`, bật đầu ra motor và cấp
quyền Nav2 qua CommandOwner cục bộ của dự án. AI mặc định chuyển sang `mppi`.
Các kiểm tra readiness, publisher conflict, giới hạn và Collision Monitor
hiện có vẫn áp dụng. Robot có thể chạy khi nhận goal; thử trong vùng trống có
giám sát, giữ nút dừng vật lý trong tầm tay.

1. Đợi camera/TF/map/AMCL và Nav2 sẵn sàng.
2. Trong RViz chọn **2D Pose Estimate** để đặt vị trí/hướng thật của robot trên
   map, kiểm tra bản đồ và robot khớp nhau.
3. Dùng **Nav2 Goal** để đặt goal ngắn. Quan sát đường dự báo người màu cam,
   đường toàn cục xanh dương và quỹ đạo tối ưu MPPI màu tím.
4. Cho người đi ngang ở khoảng cách quan sát phù hợp để đánh giá phản ứng;
   dùng **Cancel** ở panel Navigation 2 để hủy goal. Ctrl+C dừng phiên demo.

Đối chứng AI trên cùng kiểu truyền động bằng cách khởi động lại với
`--navigate social_mode:=off`, hoặc `--navigate social_mode:=shadow` để giữ
tải AI nhưng không đưa chi phí social vào MPPI. Khi `off`, RViz dùng giao diện
Nav2 thông thường. Xem kiểm tra `social_check.py` ở dưới để xác nhận MPPI nhận lưới.

**Không có robot/camera — demo quan sát tổng hợp qua ONNX thật:**

```bash
bash start_social_demo.sh --synthetic
bash start_social_demo.sh --synthetic scenario:=turning
bash start_social_demo.sh --synthetic scenario:=standing
```

Chỉ mở node demo và RViz; không khởi động Nav2, driver hay CommandOwner.
`--synthetic` không được dùng cùng `--navigate`. Dữ liệu hiển thị dưới namespace
`/demo/social/*` và có nhãn `SYNTHETIC INPUT`.

**Tùy chọn map và kiểm tra lệnh trước khi chạy:**

```bash
bash start_social_demo.sh map:="$HOME/maps/corridor_ktx109.yaml"
bash start_social_demo.sh --navigate drive_mode:=mecanum --dry-run
```

`--dry-run` chỉ kiểm tra đối số/file và in lệnh, không source ROS hay chạy node.
Script tự chọn `<map>_keepout.yaml` nếu tồn tại. Không tự dùng
`corridor_new_keepout.yaml` cho map KTX109 vì chưa xác nhận cùng hệ tọa độ/map.
Có thể truyền `keepout_mask:=/path/verified_mask.yaml` hoặc `keepout_mask:=`
để bỏ mask. Các cờ ROS như `use_camera:=false`/`use_lidar:=false` dùng lại
driver đang chạy ngoài được chuyển tiếp. Không trộn với một phiên Nav2 cũ.
Các cờ output/owner/strafe được quản lý bằng `--navigate` và `drive_mode`.

## Đo trên robot đứng yên

### Chọn hai kiểu truyền động ở Terminal 1

Sau khi cập nhật mã, chạy lại `bash setup_social.sh` và mở terminal mới.
Chọn kiểu truyền động độc lập với chế độ AI:

| Tham số | MPPI | Chuyển động ngang |
|---|---|---|
| `drive_mode:=mecanum` (mặc định) | `Omni` | Theo giới hạn `vy` hiện có |
| `drive_mode:=diff_drive` | `DiffDrive` | Khóa `vy`, nhiễu lấy mẫu `vy` và gia tốc ngang về 0; smoother cũng khóa trục Y |

DiffDrive là cách điều khiển tiến/lùi/quay trên cùng robot bánh mecanum hiện có;
không đổi firmware hay mô hình odometry của phần cứng. Lệnh cũ
`allow_strafe:=false` vẫn chọn DiffDrive. Nếu truyền cả hai cờ trái nhau, launch
báo lỗi trước khi khởi động robot. `drive_mode` áp dụng cho Nav2 và bridge cục
bộ; điều khiển tay qua Website vẫn theo cấu hình của Website.

**Terminal 1 — chọn một lệnh**, có thể thay đường dẫn map bằng map đang dùng:

```bash
# DiffDrive + AI hỗ trợ MPPI + giao diện demo
bash start_web_nav.sh "$HOME/maps/school_corridor_v2.yaml" \
  drive_mode:=diff_drive social_mode:=mppi rviz:=true

# Mecanum + cùng model AI và các giới hạn tốc độ hiện có
bash start_web_nav.sh "$HOME/maps/school_corridor_v2.yaml" \
  drive_mode:=mecanum social_mode:=mppi rviz:=true
```

Script vẫn nhận map/keepout và các cờ ROS hiện có. Với lệnh
`ros2 launch dynamuhsim_navigation navigation.launch.py` trực tiếp, thêm cùng
`drive_mode:=diff_drive` hoặc `drive_mode:=mecanum`. Khởi động in ra kiểu MPPI
và chế độ social đã chọn. Ctrl+C phiên hiện tại trước khi đổi tham số;
đây là lựa chọn lúc khởi động, không phải chuyển nóng khi robot đang chạy.

| Tham số AI | Hành vi ở cả hai kiểu truyền động |
|---|---|
| `social_mode:=off` | Navigation nền, không chạy node dự báo |
| `social_mode:=shadow` | Chạy và hiển thị AI; MPPI không nhận lưới dự báo |
| `social_mode:=mppi` | Thêm SocialGridCritic vào MPPI, đọc `/social/grid` |

Ví dụ đối chiếu với cấu hình cũ: `bash start_web_nav.sh drive_mode:=diff_drive social_mode:=off`.
Các cờ này giữ cách cấp quyền điều khiển hiện có; script Website vẫn cần
CommandOwner của Website. Với launch trực tiếp, giữ các cờ cấp quyền của quy
trình vận hành đang dùng. Xem các lệnh đầy đủ ở [hướng dẫn E09](E09_AND_CORRIDOR_README.md#31-chạy-e09-perception-lidar-tracker--yolo26n-tensorrt--rviz2).

### Demo trực quan dự báo

Khi bật social và `rviz:=true`, Terminal 1 tự mở giao diện social thay cho
giao diện Nav2 thông thường. Bảng trên khung nhìn ghi chế độ shadow/mppi,
số track đang dự báo/đứng yên/đang gom lịch sử, tuổi ảnh và thời gian tính.

| Hiển thị | Ý nghĩa |
|---|---|
| Đường xám | 8 quan sát thật, cách nhau 0,1 giây, phủ 0,7 giây lịch sử |
| Chấm xanh + ID | Vị trí hiện tại của track hình học depth |
| Đường cam + 12 chấm | Vị trí AI dự báo, từ +0,1 đến +1,2 giây |
| Nhãn +0,3 / +0,6 / +0,9 / +1,2 s | Mốc thời gian trên đúng đường dùng để tạo lưới |
| Đĩa mờ | Bán kính chiếm chỗ 0,30 m, không phải khoảng tin cậy xác suất |
| Lớp chi phí +0,6 s | Lát thời gian thứ 6 của lưới social |
| Đường xanh dương | Kế hoạch toàn cục Nav2 `/plan` |
| Đường tím | Quỹ đạo tối ưu của robot `/optimal_trajectory` khi MPPI thực thi FollowPath |
| Lớp MPPI `/trajectories` (bật trong Displays khi cần) | Các quỹ đạo ứng viên và lựa chọn của MPPI |

Track mới hiện màu vàng trong lúc chưa đủ 0,7 giây dữ liệu. Track đứng yên
hiện `STILL`, giữ vùng chiếm chỗ ở hiện tại và không vẽ đường tương lai giả.
Mất dữ liệu hợp lệ quá 250 ms sẽ xóa dự báo cũ và hiện `STALE INPUT`;
`WAITING` nghĩa là chưa có bộ depth/CameraInfo/TF mới hợp lệ. Nếu góc nhìn lệch
sau khi robot di chuyển, dùng Views → Target Frame = `base_footprint` hoặc
Focus Camera để đưa robot về giữa màn hình.

Kịch bản trình bày: cho một người đi ngang trước camera và giữ trong ảnh trên
0,7 giây; chỉ rõ đường lịch sử và đường dự báo, sau đó thử đứng yên và đổi
hướng. Chạy `shadow` trước, rồi khởi động lại với `mppi` để đối chiếu đường
robot và vùng dự báo. Kiểm tra `social_check.py` bên dưới để xác nhận controller
thực sự subscribe. Có đường AI trong RViz chỉ chứng minh dự báo đang được
hiển thị; cần lượt FollowPath thực tế để đánh giá robot tránh người.

### Demo không cần camera/robot

Sau khi build, trong terminal đã source:

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 launch mecanum_social_grid social_demo.launch.py scenario:=crossing
# Hoặc scenario:=turning / scenario:=standing
```

Demo tạo **quan sát XY tổng hợp** rồi chạy tracker và **model Social-STGCNN
ONNX thật**. Bảng trạng thái ghi rõ `SYNTHETIC INPUT`. Robot màu xanh là mốc
đứng yên; demo chỉ phát `/demo/social/{paths,slice,tracks}`, không phát lưới
điều khiển `/social/grid`, không chạy Nav2/driver/bridge. Dùng demo này để
trình bày quá trình gom lịch sử và dự báo; nó không kiểm chứng tránh người
trên phần cứng. Các lớp Map/Robot/Depth/Nav2 trống là bình thường khi không có
robot; có thể bỏ chọn chúng trong Displays. Đặt `rviz:=false` nếu chỉ cần dữ liệu.

### Đo dữ liệu camera thật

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
cho phép trục Y trong chế độ mecanum; chế độ DiffDrive khóa trục Y ở cả MPPI
và smoother. Giữ nguyên các giới hạn hiện có khi so sánh hai chế độ.
Các thử nghiệm offline dùng cảm biến hoặc quan sát tổng hợp. Chưa xác nhận
độ ổn định ID, tải xử lý hay khả năng tránh người trên robot thật.

Chi phí dự báo không thay thế costmap, Collision Monitor và dừng khẩn cấp.
Node không phát vận tốc. Trước khi cấp quyền điều khiển, kiểm tra quy trình
[Website và CommandOwner](website_ros_integration.md) của đội và thử với vật
mềm trong khu vực trống có giám sát.
