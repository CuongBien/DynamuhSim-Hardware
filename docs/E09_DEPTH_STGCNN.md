# D435i RGB-D, YOLO26n và Social-STGCNN cho E09

Khi bật social, nguồn mặc định là `social_source:=yolo_rgbd`. Một driver D435i
phát ảnh màu và depth căn chỉnh theo màu. YOLO chỉ nhận ảnh RGB. Node C++ lấy
mẫu depth trong vùng thân người mà YOLO phát hiện, lọc ngoại lai, tính vị trí
3D theo CameraInfo màu rồi đổi sang `odom` tại thời điểm chụp.

| Bước | Đầu vào và đầu ra | Điều kiện |
|---|---|---|
| D435i | RGB8, Z16 đã align, CameraInfo màu ở 640×480, 15 FPS | Cùng kích thước và frame quang học, chênh thời gian tối đa 40 ms |
| YOLO26n TensorRT | `/perception/human_detections`, kiểu `HumanDetectionArray` | Lớp person, mặc định tin cậy ≥ 0,45. Depth 0,25–8 m, ít nhất 12 mẫu trong vùng đo |
| Tracker | Tọa độ XY theo mét trong `odom`, tối đa 12 ID | Chỉ nhận vị trí hữu hạn, có depth và TF. Bỏ ảnh cũ, sai frame hoặc trùng timestamp |
| Social-STGCNN | 8 mẫu cách 0,1 giây (Full52) hoặc 0,4 giây (ETH) → 12 vị trí tương lai | Dùng timestamp ảnh RGB xuyên suốt. ID đủ lịch sử được ngoại suy tối đa 0,5 giây khi sót nhận diện, quá mức đó thì tạo ID mới |
| MPPI | `/social/grid` khi chọn `mppi`, `/shadow/grid` khi quan sát | Best effort, hàng đợi 1. Launch đặt tuổi lưới tối đa cho critic là 600 ms |

Khi không phát hiện người, node phát lưới chi phí bằng 0. Nếu có phát hiện nhưng
không có vị trí 3D hợp lệ, node bỏ khung đó. Không có dự báo không có nghĩa là
đường đi an toàn. Costmap LiDAR và Collision Monitor vẫn cần thiết.

Chọn `social_source:=depth` khi cần đối chứng hình học, ví dụ camera đặt thấp
chỉ thấy chân. Chế độ này không chạy YOLO và có thể bắt cả ghế hoặc xe đẩy.
Hai chế độ dùng chung tracker, model và critic. Không tự đổi nguồn khi lỗi.

[V3 Full52](SOCIAL_V3.md) thêm `social_planning:=predictive` khi chạy MPPI.
Đây là mặc định với `mppi` + `dual` ([V4](SOCIAL_V4.md)), `full52`, `cv8`, `tutr`, `imm`, `full52_robust` hoặc `tutr_robust`. `dual` dùng bộ né V4,
các model còn lại dùng bộ né V3. Chế độ `grid` hỗ trợ mọi model.

## TUTR

`social_profile:=tutr` chạy TUTR Full52 qua cùng giao diện model. Mỗi người có hệ tọa độ
riêng (gốc ở vị trí cuối), tối đa 7 người gần nhất trong 2 m. Model cho 50 quỹ đạo kèm
điểm. Node dùng quỹ đạo điểm cao nhất. Chỉ số của nó nằm ở `tracks[].mode` trong
`/social/tracks`. Hai mode đứng đầu thường gần bằng điểm nhau, nên một thay đổi nhỏ ở đầu
vào hoặc phép làm tròn có thể đổi mode và làm đường dự báo nhảy.

`tutr.onnx` xuất với batch 1. [tutr_onnx.py](../ros2/mecanum_social_grid/scripts/tutr_onnx.py)
sửa các hằng số shape khi nạp để chạy mọi người trong một batch, không cần checkpoint. File
gốc không đổi và vẫn được kiểm SHA-256. Engine TensorRT build từ bản FP16 của cùng đồ thị,
đầu vào và đầu ra giữ FP32. Kiểu dữ liệu nằm trong ONNX nên dùng được cả TensorRT 10 và 11.
Sai số cho phép so với CPU: 0,01 m trên cả 50 quỹ đạo và 0,1 điểm.

## IMM

`social_profile:=imm` chạy bộ lọc Kalman hai mô hình: vận tốc đều (CV) và rẽ đều (CT). Chỉ
dùng NumPy trên CPU, không cần ONNX hay TensorRT. Mỗi khung có phép đo, bộ lọc trộn trạng
thái, dự đoán, cập nhật rồi tính lại xác suất từng mô hình
([imm_core.py](../ros2/mecanum_social_grid/scripts/imm_core.py)).

Đầu ra là trung bình có trọng số của hai mô hình tại 12 điểm cách nhau 0,1 s. Mỗi người trong
`/social/tracks` có thêm `model_probability` (`cv`, `ct`), `turn_rate` (rad/s) và `covariance`
(12 bộ `[xx, xy, yy]`, m²). MPPI chưa dùng ba trường này.

Trạng thái theo từng ID:

| Sự kiện | Trạng thái |
|---|---|
| Phép đo thật đầu tiên của ID | Tạo mới, vận tốc chưa biết |
| Phép đo thật tiếp theo | Dự đoán đến đúng mốc đo rồi cập nhật |
| Khung không có phép đo của ID | Giữ nguyên. Dự báo tính từ trạng thái cũ, không ghi lại |
| Mất đo quá `max_gap_s` rồi có lại | Bắt đầu lại từ phép đo mới |
| Tracker bỏ ID, hoặc đồng hồ, frame odom hay luồng dữ liệu đặt lại | Xóa |

Vị trí ngoại suy không bao giờ được dùng để cập nhật. Vì vậy `imm` từ chối chạy với nguồn
`fused` khi `social_fused_ids:=false` (E0).

**Lọc hai lần.** Vị trí từ nguồn `fused` đã qua EKF của bộ hợp nhất. Với LiDAR, vị trí còn qua
bộ lọc của tracker LiDAR trước đó. Sai số giữa các khung vì thế tương quan với nhau, còn IMM
coi chúng độc lập. Hậu quả là IMM bắt cú rẽ chậm hơn và hiệp phương sai nhỏ hơn sai số thật.
`fused_covariance_scale` lớn hơn 1 làm hiệp phương sai đúng hơn nhưng tăng độ trễ khi rẽ. Khi
đánh giá offline, dùng phép đo thô. Khi chạy thật, chỉ `yolo_rgbd` có phép đo chưa qua lọc.

Tham số nằm trong [imm.yaml](../ros2/mecanum_social_grid/config/imm.yaml). Giá trị hiện tại
chọn trên quỹ đạo tổng hợp, chưa phải trên người thật. `social_imm_config:=/đường/dẫn/imm.yaml`
dùng file khác mà không cần build lại.

Chỉnh tham số trên tập validation, rồi chấm một lần trên tập test:

```bash
python3 ros2/mecanum_social_grid/tools/tune_imm.py --data raw.csv --output ~/imm_val.yaml
python3 ros2/mecanum_social_grid/tools/forecast_eval.py --data raw.csv --split test --config ~/imm_val.yaml
```

CSV cần các cột `recording, person, stamp_ns, x, y, split`. Cột tùy chọn nằm trong phần đầu của
`forecast_eval.py`. Script chỉnh tham số chỉ nhận `split=val` và từ chối một bản ghi nằm ở hai
tập. Dữ liệu xuất từ `fused` phải kèm `--filtered`. Bỏ `--data` thì cả hai script dùng quỹ đạo
tổng hợp, và kết quả đó không nói gì về người thật.

## Đổi thời gian dự báo giữa Full52 và ETH

Chọn `social_profile` khi khởi chạy. Dừng phiên cũ bằng Ctrl+C trước khi đổi.
Tham số chỉ đọc trong phiên, độc lập với `social_mode`, `social_backend` và `drive_mode`.

| social_profile | Checkpoint | Bước | Khoảng từ mẫu đầu đến mẫu thứ 8 | 12 bước dự báo |
|---|---|---|---|---|
| `full52` | `stgcnn.onnx`, đầu vào đềximét | 100 ms | 0,7 s | 1,2 s |
| `eth` | [ONNX ETH](../ros2/mecanum_social_grid/model/stgcnn_eth.onnx), đầu vào mét | 400 ms | 2,8 s | 4,8 s |
| `near_far` | Full52 và [mạng xa](../ros2/mecanum_social_grid/model/NOTICE-FAR.md), xem [gần và xa](GAN_XA.md) | 100 ms và 400 ms | 0,7 s và 2,8 s | 4,8 s |
| `jmid` | [jmid.onnx](../ros2/mecanum_social_grid/model/NOTICE-JMID.md), xem [JMID](JMID.md) | 100 ms và 400 ms | 0,7 s và 2,8 s | 4,8 s |
| `jmid_risk` | như `jmid`, xem [JMID_RISK](JMID_RISK.md) | 100 ms và 400 ms | 0,7 s và 2,8 s | 4,8 s |
| `cv8` | Không có. Hồi quy vận tốc không đổi trên 8 điểm | 100 ms | 0,7 s | 1,2 s |
| `tutr` | [ONNX TUTR](../ros2/mecanum_social_grid/model/NOTICE-TUTR.md), đầu vào mét | 100 ms | 0,7 s | 1,2 s |
| `full52_robust` | [Full52 train lại](../ros2/mecanum_social_grid/model/NOTICE-ROBUST.md), đầu vào đềximét | 100 ms | 0,7 s | 1,2 s |
| `tutr_robust` | [TUTR train lại](../ros2/mecanum_social_grid/model/NOTICE-ROBUST.md), đầu vào mét | 100 ms | 0,7 s | 1,2 s |
| `imm` | Không có. [imm.yaml](../ros2/mecanum_social_grid/config/imm.yaml) | 100 ms | Mọi phép đo của ID, tối thiểu 0,7 s | 1,2 s |

Tracker vẫn nhận quan sát ở nhịp cảm biến. Khoảng 400 ms dùng để nội suy
lịch sử và đặt mốc tương lai, không phải chu kỳ camera. Trong lúc thu lịch sử
hoặc khi track bị giữ tĩnh, lưới lặp vị trí hiện tại. ETH cần giữ ID lâu hơn
Full52 nên có thể bắt đầu dự báo muộn hơn. Cả hai dùng đường trung bình XY,
không chọn mẫu tốt nhất dựa trên tương lai như lúc đánh giá benchmark.

`TimedGrid.msg` có thêm `step_ns`. Build lại cả node phát và plugin MPPI,
không trộn các workspace cũ và mới. Lưới vẫn rộng 6 × 6 m và có 13 lát.
MPPI nội suy theo thời gian từng lát và tuổi ảnh. Với cấu hình hiện tại
35 × 0,05 s, quỹ đạo ứng viên của robot chỉ dài 1,75 s kể cả khi ETH dự báo
người đến 4,8 s. Các điểm nằm ngoài lưới vẫn được hiển thị trên RViz.

Sau khi cài đặt, chọn một lệnh cho mỗi phiên.

```bash
bash start_social_demo.sh --synthetic social_profile:=eth
bash start_social_demo.sh social_profile:=eth social_mode:=shadow
bash start_social_demo.sh social_profile:=full52 social_mode:=shadow
```

Trong terminal đã source cùng workspace, dùng
`ros2 topic echo /demo/social/tracks --once` cho demo tổng hợp hoặc
`ros2 topic echo /social/tracks --once` cho camera. ETH phải có
`social_profile=eth`, `step_ns=400000000`, `history_s=2.8`, `horizon_s=4.8`.
Khi đã kiểm tra shadow, có thể thêm `social_profile:=eth` vào lệnh
`start_social_demo.sh --navigate` hiện dùng hoặc chọn
`bash start_web_nav.sh social_mode:=mppi social_profile:=eth`.
[start_web_nav.sh](../start_web_nav.sh) mặc định chạy `mppi`, `fused` và V3. Thêm `social_mode:=off`
để chạy nền. Launch trực tiếp cũng dùng các mặc định này. Quyền motor vẫn do Website cấp.

### Nguồn checkpoint ETH

[val_best.pth của tác giả](https://github.com/abduallahmohamed/Social-STGCNN/blob/333d3a57b4d2705e129b21aefefa09c79b2b9ae1/checkpoint/social-stgcnn-eth/val_best.pth)
được giữ nguyên tại [tools/social-stgcnn-eth](../ros2/mecanum_social_grid/tools/social-stgcnn-eth/val_best.pth)
với [giấy phép MIT](../ros2/mecanum_social_grid/model/LICENSE-Social-STGCNN).
Đây là checkpoint cho bài đánh giá ETH. Robot chỉ tải bản ONNX hoặc engine TensorRT.
Để tái tạo bản ONNX trên máy phát triển với PyTorch 2.13.0 CPU, ONNX 1.19.1
và ONNX Runtime 1.31.0, dùng checkout của tác giả tại commit trên và chạy
`python3 ros2/mecanum_social_grid/tools/export_eth.py /path/to/Social-STGCNN --output /tmp/stgcnn_eth.onnx`.
Script xác minh mã nguồn, trọng số và đối chiếu PyTorch với ONNX cho 1–12 người.

## Lấy mã và cài đặt

Trên Jetson, dừng phiên navigation cũ. Mở terminal mới trong môi trường ROS 2
Jazzy của đội và vào thư mục checkout `DynamuhSim-Hardware` hiện có.

```bash
export DYNAMUHSIM_WS="$HOME/dynamuhsim_ros2_ws"
bash setup_social.sh
```

[Script cài đặt](../setup_social.sh) dùng Python 3.12 hệ thống, tạo môi trường
`~/.local/share/dynamuhsim/stgcnn-venv` với `--system-site-packages` để dùng
TensorRT/CUDA sẵn có của JetPack và cài [các thư viện Python](../ros2/mecanum_social_grid/model/requirements.txt)
bằng pip. Cần mạng để tải wheel lần đầu. Repo đã chứa [model ONNX Full52](../ros2/mecanum_social_grid/model/stgcnn.onnx)
và [plugin MPPI](../ros2/mecanum_social_grid/src/critic.cpp). Setup dùng lại cache hợp lệ hoặc build engine
TensorRT GPU FP32 (tối đa 12 track), kiểm tra đầu ra GPU so với CPU rồi build ROS.
Để chạy camera RGB-D cần JetPack có CUDA Toolkit (`nvcc`), TensorRT và
engine YOLO26n. Mặc định dùng `~/.dynamuhsim/models/yolo26n_fp16.engine`.
Đổi bằng `yolo_engine_path:=/path/model.engine`. Nếu chưa có engine, dùng
ONNX YOLO26n của dự án và `trtexec` trên chính Jetson.

```bash
CONVERT_PYTHON=/path/venv/bin/python bash ros2/dynamuhsim_perception/scripts/build_yolo_trt_engine.sh "$HOME/yolo26_demo/yolo26n.onnx"
```

Bản FP16 được chuyển bằng NVIDIA ModelOpt AutoCast vì TensorRT 11 đã bỏ `--fp16`. Cách cài ModelOpt nằm ở đầu script. Nếu không có ModelOpt, thêm hai tham số cuối `"$HOME/.dynamuhsim/models/yolo26n_fp32.engine" fp32` rồi truyền `yolo_engine_path:=` tới file đó khi chạy.

Build engine có thể mất vài phút. Dừng navigation trước khi build.

Script build tuần tự các package đến `dynamuhsim_navigation` trong
`~/dynamuhsim_ros2_ws` theo mặc định. Khi không khai báo `DYNAMUHSIM_WS`,
web, demo và `v4.sh` cùng chọn bản build mới nhất của đúng thư mục mã đang chạy ([social_env.sh](../social_env.sh)).
Workspace của nhánh khác bị từ chối kèm hướng dẫn. Mỗi thư mục mã cần một workspace riêng.
Giữ nguyên vị trí repo sau khi build vì dùng symlink. Setup kiểm tra cả
ROS message binding và tạo lại nếu còn mã cũ từ nhánh khác.
Launch tự chạy riêng `human_detector_node`. Không chạy thêm
`dynamic_perception.launch.py`. Nếu đã có node YOLO riêng đang phát
`/perception/human_detections`, chọn `social_start_yolo:=false`.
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

[Node YOLO](../ros2/dynamuhsim_perception/src/human_detector_node.cpp) giữ
buffer ROS của ảnh đang xử lý, chỉ xếp một khung tiếp theo và tra TF một lần
cho mọi người trong ảnh. [Kernel CUDA](../ros2/dynamuhsim_perception/src/yolo_preprocess.cu)
đọc RGB8 từ vùng nhớ mapped của Jetson, ghép padding, đổi sang NCHW và chuẩn hóa
thẳng vào tensor GPU. Ảnh 640×480 vào engine 640×640 chỉ cần padding.
TensorRT chạy bằng CUDA Graph. CPU chờ bằng blocking event và chỉ nhận kết quả
nhỏ. Vẫn có một lần chép RGB từ ROS vào buffer mapped. Ảnh debug chỉ được vẽ
khi có người xem. Python nhận vị trí người, không nhận thêm ảnh raw depth.

`social_backend:=tensorrt` điều khiển riêng model dự báo. Model dùng
TensorRT GPU, pinned host buffers và CUDA Graph riêng cho từng số track 1–12 để giảm chi phí CPU gửi kernel. Chờ GPU qua
blocking event, tái sử dụng buffer và không thêm người giả để padding.
Với Full52 và ETH, FP32 giữ đầu ra gần bản tham chiếu; setup kiểm tra sai số với `rtol/atol=2e-4`.

Engine được lưu trong `~/.cache/dynamuhsim/stgcnn/` và `~/.cache/dynamuhsim/tutr/` (hoặc `XDG_CACHE_HOME`),
tên chứa mã model, phiên bản TensorRT và kiến trúc GPU. Runtime chỉ nạp engine,
không build trong callback hay âm thầm fallback CPU. GPU/CUDA/engine không sẵn
sàng sẽ báo lỗi và hướng dẫn chạy lại setup. Có thể chỉ định engine đã build
bằng `DYNAMUHSIM_SOCIAL_ENGINE` cho Full52, `DYNAMUHSIM_SOCIAL_ETH_ENGINE`
cho ETH và `DYNAMUHSIM_SOCIAL_TUTR_ENGINE` cho TUTR. Setup kiểm tra từng engine riêng. Không dùng engine từ nguồn
không tin cậy. Engine không được commit vì phụ thuộc Jetson/TensorRT.

```bash
bash setup_social.sh
bash start_social_demo.sh social_backend:=tensorrt
# Hoặc demo robot di chuyển với goal trong RViz:
bash start_social_demo.sh --navigate social_backend:=tensorrt
```

Log và bảng RViz ghi rõ `backend=tensorrt` / `TensorRT GPU`;
`/social/tracks` (hoặc `/demo/social/tracks`) cũng có `backend: "tensorrt"`.
Chỉ chọn `social_backend:=cpu` khi cần đối chứng; môi trường không có GPU
có thể chạy setup bằng `DYNAMUHSIM_SOCIAL_BACKEND=cpu bash setup_social.sh`.
Bản setup CPU bỏ qua gói detector CUDA. Dùng `social_source:=depth social_backend:=cpu`
hoặc `--synthetic social_backend:=cpu` trên máy không có JetPack. YOLO luôn cần GPU.

OpenCV được giới hạn 1 worker (máy kiểm tra mặc định mở 6 worker), và RViz
demo giới hạn 10 FPS để giảm tranh chấp CPU với Nav2. Khâu lấy mẫu depth
trong khung người, TF, tracking và Nav2 vẫn chạy CPU.
[Kernel dựng lưới](../ros2/mecanum_social_grid/src/raster.cu) tính 13 lớp chi phí
trên CUDA cùng stream với STGCNN. Khi không có người, CPU chỉ tạo lưới rỗng.
Mặt nạ chiếm chỗ chỉ được tính khi có subscriber. Setup đối chiếu với NumPy,
yêu cầu mặt nạ giống hệt và mỗi ô chi phí chênh tối đa 1 trên thang 0–100. Chuyển model sang GPU không đồng nghĩa tổng
tải máy luôn thấp; cần đo cùng camera/goal khi đánh giá tải toàn stack.

Kiểm tra GPU độc lập, không chạy robot, trong terminal đã source ROS:

```bash
~/.local/share/dynamuhsim/stgcnn-venv/bin/python \
  ros2/mecanum_social_grid/test/check_gpu.py
```

Thêm tên profile (`check_gpu.py tutr`) để chỉ kiểm tra một model. `--cpu-only` chỉ đo bản CPU
trên máy không có GPU. Khi không có cờ này, thiếu GPU là lỗi.

Script đối chiếu 1–12 track, đổi kích thước qua lại, người đứng yên, rồi in
P50/P95 với 1, 4, 8, 12 người và **CPU time mỗi suy luận** của cả hai backend. Đây là benchmark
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

### Kết quả kiểm tra trên Jetson của dự án

Trên Orin Nano, so cùng engine YOLO26n và một ảnh RGB 640×480 lặp lại 120 lần
sau 15 lượt làm nóng. Bốn khung người và confidence giữ nguyên. Bảng dưới
đo thời gian CPU của từng hàm. Lưới dùng quỹ đạo tổng hợp, 100 lượt mỗi cấu
hình, không có subscriber mặt nạ. Các giá trị không đại diện tổng tải robot.

| Công đoạn | Trước | Sau |
|---|---:|---:|
| Chuẩn bị RGB, YOLO TensorRT, giải mã | 5,40 ms | 0,41–0,48 ms |
| Dựng lưới 1 track | 2,31 ms | 0,18 ms |
| Dựng lưới 4 track | 3,15 ms | 0,18 ms |
| Dựng lưới 12 track | 5,29 ms | 0,23 ms |

Khi phát lại `school_corridor_roundtrip` từ giây 190 trong 20 giây ở chế độ
shadow, một lượt đo có 442 lượt phát hiện, 439 vị trí trong `odom`, 196 lưới
khớp timestamp và 82 khung marker có dự báo chuyển động. P95 của YOLO là
5,34 ms. P95 tuổi lưới khi phát là 158,38 ms theo clock của bag. Có khung
bị bỏ do độ trễ hoặc thiếu TF. Số liệu thay đổi theo lần phát lại.

Kiểm tra với controller ở trạng thái inactive đã xác nhận MPPI đăng ký
`/social/grid` cho cả hai kiểu truyền động. Có lượt thử ảnh mẫu bị gián đoạn
quá 250 ms. Với RGB-D, công cụ đo dùng mốc 250 ms, còn critic hiện dùng 600 ms. Đo lại bằng
`social_check.py` và kiểm tra `grid_expirations` trước khi dùng thử có giám sát.

## Kiểm tra khi Jetson khởi động lại hoặc nghi thiếu RAM

Setup dùng lại engine TensorRT đã kiểm tra để tránh chạy tactic search mỗi lần.
Chỉ dùng `tensorrt_backend.py --model ros2/mecanum_social_grid/model/stgcnn.onnx --force`
khi thực sự cần build lại engine. Hai chương trình native từng bị phát hiện 0 byte
sau lần reset ngày 20/12/2026. Script setup và demo kiểm tra ELF trước khi chạy,
setup đồng bộ các file native đã kiểm tra xuống đĩa. Nếu báo file hỏng, build sạch
riêng package liên quan trước khi chạy lại. Không tự coi reset toàn máy là OOM
nếu chưa có bằng chứng trong log kernel hoặc mẫu RAM.

Log setup, demo và mẫu RAM mỗi giây được lưu ở
`~/.local/state/dynamuhsim/logs`, đổi thư mục bằng `DYNAMUHSIM_LOG_DIR`.
File `*.memory.jsonl` ghi MemAvailable, swap, bộ đếm oom_kill, nhiệt độ và
điện áp/dòng module theo boot ID. Xem [kết quả điều tra reset](diagnostics/2026-12-20-jetson-reset.md).
Bộ ghi mẫu không điều khiển robot và tự dừng khi tiến trình setup/launch kết thúc.
Khi kiểm tra tải khởi động, chạy build riêng rồi mới mở demo. Có thể chọn
`rviz:=false` trong lượt đo để biết mức tải của pipeline trước khi thêm giao diện.
Các lớp bảo vệ vẫn giữ nguyên.

USB đã được kiểm tra với webcam Wed Camera `32e6:9221` ở 480 Mb/s và RealSense
D435i `8086:0b3a` ở 5 Gb/s. Driver RealSense lấy RGB và depth của D435i,
không lấy RGB webcam rời. Chuyển sang RGB webcam đòi hỏi hiệu chuẩn giữa hai
camera và đồng bộ timestamp, không thể chỉ đổi topic màu. Dùng liên kết
`/dev/v4l/by-id` khi cần mở webcam, vì số `/dev/videoN` có thể thay đổi.

## Bảo vệ vùng chưa quan sát trong demo robot thật

Script `start_social_demo.sh` mặc định bật `use_depth_costmap`,
`use_traversability_costmap`, `use_traversability_safety` và
`traversability_strict`. Các lớp này vẫn chạy khi `social_mode:=off` để
so sánh AI trên cùng cấu hình bảo vệ. Một node C++ dùng lại raw depth D435i
ở tối đa 10 Hz để tạo vật cản và bằng chứng mặt sàn. Bước này dùng CPU nên cần
đo tổng tải khi chạy đủ stack, kể cả khi hai model AI dùng TensorRT GPU.

Đường lệnh là Nav2 → smoother → mux → CommandOwner → kiểm tra mặt sàn →
Collision Monitor với LiDAR và depth → CommandOwner → firmware. Bộ kiểm tra
xét cả chuyển động yêu cầu và vận tốc odometry đang đo. Thiếu dữ liệu camera,
LiDAR, mặt sàn hoặc odometry hợp lệ sẽ chặn lệnh chuyển động. Kiểm tra chẩn đoán
trong terminal đã source ROS và workspace.

```bash
ros2 topic echo /traversability/safety_diagnostics --once
```

- `GROUND_UNKNOWN` nghĩa là phần thân robot sắp quét vào vùng chưa có bằng chứng
  mặt sàn. Chế độ strict yêu cầu dừng. Robot có thể chưa đi được ngay từ vị trí
  khởi động nếu vùng sát thân nằm ngoài ảnh.
- `EDGE_DETECTED` nghĩa là vùng quét chạm ô nguy hiểm hoặc vật cản đã đánh dấu.
- `SENSOR_LOST` hoặc `ODOMETRY_LOST` yêu cầu kiểm tra cảm biến, TF và timestamp.
- `SAFE` chỉ mô tả các kiểm tra trên dữ liệu hiện có, không chứng nhận toàn bộ
  không gian quanh robot đã được quan sát.

Lưới mặt sàn bao phủ x từ −0,60 đến +2,40 m theo thân robot. Dữ liệu sàn
quan sát thật trong phần sát thân được giữ để tránh chặn do cắt lưới ở x=0,18 m.
Các ô không có quan sát vẫn là unknown. Sau khi đổi mã C++, cần chạy lại setup
để build `rgbd_obstacle_cloud_node`. Việc mở rộng lưới không làm camera nhìn
được gần hơn giới hạn quang học của nó.

Bộ nhớ mặt sàn chỉ giữ ô từng quan sát thật trong tối đa 2,5 giây. Không suy ra
vùng gần, bên hông hoặc phía sau là trống chỉ vì nhìn thấy sàn ở phía trước.
Vật mới xuất hiện trong vùng mù của cả camera lẫn LiDAR vẫn có thể không được
phát hiện. Camera thấp có thể bỏ sót phần thân người, LiDAR có thể bỏ sót vật
thấp hơn mặt quét. Cần kiểm tra góc lắp, chiều cao và vùng phủ trên phần cứng.
Nếu robot bị chặn bởi vùng mù, điều chỉnh vùng quan sát và kiểm tra cảm biến
thay vì coi vùng chưa biết là đường trống. Các bài thử phần mềm không xác nhận
khoảng dừng hay khả năng chống va chạm trên robot thật.

## Demo độc lập không cần Website

[start_social_demo.sh](../start_social_demo.sh) là điểm chạy riêng cho chức năng
mới của dự án. RViz hiển thị người từ YOLO + depth, ID, dự báo và chi phí MPPI. Script không gọi Website, backend HTTP hoặc `~/pbl6-web-bridge`.
Script tự source ROS 2 và các overlay đã cài. Mặc định dùng map
`~/maps/corridor_ktx109.yaml`, Mecanum và mở RViz.

Sau khi cập nhật mã, chạy `bash setup_social.sh` một lần. Dừng phiên robot và
Website bridge cũ bằng Ctrl+C ở các terminal của chúng để tránh trùng driver
và nguồn lệnh. Script không tự kill tiến trình hay gửi goal.

**Một terminal — xem dự báo từ camera thật, motor tắt:**

```bash
cd ~/DynamuhSim-Hardware
bash start_social_demo.sh
```

Script chạy driver/odometry, map/AMCL, Nav2, node AI ở `shadow` và RViz.
Cho người đi ngang trước camera ít nhất 0,7 giây (ETH cần 2,8 giây). Quan sát đường xám, chấm xanh,
đường cam và các mốc tương lai. Chưa cần đặt goal để xem AI dự báo.
Mặc định cả `enable_motor_output` và `auto_authorize_nav` đều tắt.

**Demo robot tránh người và nhận goal trực tiếp trong RViz — chọn một:**

```bash
bash start_social_demo.sh --navigate
# Hoặc, sau khi Ctrl+C phiên trên:
bash start_social_demo.sh --navigate drive_mode:=mecanum
```

`--navigate` dùng `external_command_owner:=false`, bật đầu ra motor và cấp
quyền Nav2 qua CommandOwner cục bộ của dự án. AI mặc định chuyển sang `mppi`.
Các kiểm tra readiness, publisher conflict, giới hạn và Collision Monitor
hiện có vẫn áp dụng. Robot có thể chạy khi nhận goal; thử trong vùng trống có
giám sát, giữ nút dừng vật lý trong tầm tay.

1. Đợi camera/TF/map/AMCL và Nav2 sẵn sàng.
2. Trong RViz, dùng **Fixed Frame** `map` và **2D Pose Estimate** để đặt vị trí
   và hướng thật của robot. Kiểm tra bản đồ và robot khớp nhau.
3. Dùng **Nav2 Goal** để đặt goal ngắn. Quan sát đường dự báo người màu cam,
   đường toàn cục xanh lá và quỹ đạo tối ưu MPPI màu tím.
4. Cho người đi ngang ở khoảng cách quan sát phù hợp để đánh giá phản ứng;
   dùng **Cancel** ở panel Navigation 2 để hủy goal. Ctrl+C dừng phiên demo.

RViz mở góc nhìn từ trên xuống. **LaserScan** là chấm đỏ từ LiDAR C1,
**DepthObstacles** là điểm xanh từ D435i và **Robot Footprint** là viền xanh lam.
**Global Costmap** phủ toàn bản đồ và **Local Costmap** đi theo robot. Dùng
panel **Displays** để bật thêm lưới mặt sàn D435i, ảnh YOLO + depth hoặc các
quỹ đạo ứng viên MPPI khi cần kiểm tra riêng.

Nếu Nav2 chờ `odom` hoặc depth báo `fail_stop`, kiểm tra luồng dữ liệu ở
terminal khác, dùng cùng `ROS_DOMAIN_ID` với phiên demo:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout 8s ros2 topic echo /dynamuhsim/joint_states --qos-reliability best_effort --once
timeout 8s ros2 run tf2_ros tf2_echo odom base_footprint
timeout 8s ros2 topic echo /camera/camera/aligned_depth_to_color/image_raw --qos-reliability best_effort --field header --once
ros2 lifecycle get /controller_server
```

Agent chỉ mở cổng serial thì chưa đủ. Cần thấy ESP32 bắt tay và có joint states
thật trước khi EKF tạo `odom`. Nếu RealSense thoát và luồng depth mất, dừng phiên
demo để kiểm tra driver. Chỉ gửi goal khi các luồng trên đã có dữ liệu, localizer
khớp với map và controller ở `active`.

Nếu Nav2 nhận goal nhưng bánh xe đứng yên, quan sát các giá trị `*_requested`,
`*_limit` và `ground_mode` của lớp bảo vệ khi goal còn hoạt động:

```bash
ros2 topic echo /traversability/safety_diagnostics
```

`GROUND_UNKNOWN` nghĩa là hướng chuyển động đi vào sàn chưa quan sát.
`FALLBACK_Z` nghĩa là camera còn phát depth nhưng bộ lọc chưa xác nhận được
mặt phẳng sàn mới. Bật **Mặt sàn D435i** và kiểm tra vùng sát footprint của
robot khi xe đứng yên. LiDAR vẫn phục vụ tránh vật cản và định vị.

Cao độ tâm D435i của xe demo là **0,21 m**. Khi thay giá đỡ, truyền
`camera_height_m:=0.21` và `camera_pitch_deg` theo phép đo trên xe. Góc cúi
xuống là góc dương. Kiểm tra bản đồ mặt sàn khi motor còn ngắt, vì hiệu chuẩn
đúng TF chỉ sửa phép chiếu và vùng mù vẫn phụ thuộc hướng lắp thực tế.

Trong khu vực sàn phẳng đã kiểm tra, có thể chạy demo chậm bằng:

```bash
bash start_social_demo.sh --navigate flat_floor_demo:=true
```

Chế độ này giữ D435i để phát hiện vật thấp, LiDAR, Collision Monitor và kiểm
tra mép sàn đã phát hiện. Vùng sàn chưa quan sát được đi qua ở mức `CAUTION`
khi camera vẫn xác nhận được sàn và các cảm biến còn dữ liệu mới. Giới hạn
trước lớp bảo vệ của Mecanum là 0,22 m/s khi tiến, 0,12 m/s khi lùi và
0,15 m/s khi đi ngang. DiffDrive dùng 0,16 m/s khi tiến và 0,10 m/s khi lùi.
MPPI có thể chọn đi lùi theo đường đi và vẫn ưu tiên nhẹ
đi tiến. Chỉ dùng trong vùng đã kiểm tra không có bậc, hố, mép sàn hay vật
thấp nằm sẵn sát bánh xe trong vùng mù. Kiểm tra khoảng trống phía sau
trước khi thử lùi vì D435i hướng về phía trước.

Nếu log lặp `GROUND_UNKNOWN` rồi `Failed to make progress`, dùng cấu hình
`flat_floor_demo:=true` cho lần chạy tiếp theo trên đoạn sàn đã kiểm tra.
Chế độ này tính một đoạn dịch chuyển 12 cm là tiến triển với cấu hình Nav2
mặc định. Nav2 vẫn báo lỗi nếu xe không tiến triển trong 12 giây.

Để thử riêng lớp tránh vật cản của Nav2, dừng phiên cũ rồi thay
`flat_floor_demo:=true` bằng `use_traversability_safety:=false` trong lệnh chạy.
Nav2 vẫn qua Collision Monitor dùng `/scan` và `/camera/obstacles_cloud` và
vẫn giữ depth costmap. Chế độ này bỏ kiểm tra mặt sàn ngay trước lệnh motor,
nên chỉ thử trên đoạn sàn phẳng đã kiểm tra, cách xa bậc và mép sàn.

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
để bỏ mask. Các đối số ROS bổ sung được chuyển tiếp. Navigation tự bật driver
D435i khi lớp depth hoặc traversability cần dữ liệu. Không chạy thêm một driver
D435i hoặc một phiên Nav2 song song.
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
| Đường xám | 8 mẫu nội suy, phủ 0,7 s (Full52) hoặc 2,8 s (ETH) |
| Chấm xanh + ID | Vị trí người trong `odom` hoặc cụm hình học nếu chọn `depth` |
| Đường cam + 12 chấm | Dự báo từ +0,1 đến +1,2 s (Full52) hoặc +0,4 đến +4,8 s (ETH) |
| Nhãn thời gian | Bước 3, 6, 9 và 12 của profile đã chọn |
| Đĩa mờ | Bán kính chiếm chỗ 0,30 m, không phải khoảng tin cậy xác suất |
| Lớp chi phí +0,6 s | Bước 6 (Full52) hoặc nội suy giữa bước 1 và 2 (ETH) |
| Đường xanh lá trong demo Nav2 | Kế hoạch toàn cục Nav2 `/plan` |
| Đường tím | Quỹ đạo tối ưu của robot `/optimal_trajectory` khi MPPI thực thi FollowPath |
| Lớp MPPI `/trajectories` (bật trong Displays khi cần) | Các quỹ đạo ứng viên và lựa chọn của MPPI |

Track mới hiện màu vàng trong lúc chưa đủ lịch sử. Track đứng yên
hiện `STILL`, giữ vùng chiếm chỗ ở hiện tại và không vẽ đường tương lai giả.
Mất dữ liệu hợp lệ quá 250 ms sẽ xóa dự báo cũ và hiện `STALE INPUT`;
`WAITING` nghĩa là chưa có bộ depth/CameraInfo/TF mới hợp lệ. Nếu góc nhìn lệch
sau khi robot di chuyển, dùng Views → Target Frame = `base_footprint` hoặc
Focus Camera để đưa robot về giữa màn hình.

Kịch bản trình bày: cho một người đi ngang trước camera và giữ trong ảnh trên
0,7 giây với Full52 hoặc 2,8 giây với ETH. Quan sát hai đường rồi thử đứng yên và đổi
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
  bật `align_depth.enable:=true` trên driver đó rồi chạy YOLO và dự báo.
  Launch này không tự thay tham số camera ngoài, khởi động driver, Nav2 hay bridge.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 launch mecanum_social_grid social_depth.launch.py
```

**Terminal B** dùng cùng ROS_DOMAIN_ID. Đợi camera và odometry ổn định vài giây.
Cho một người đi ngang ở 1,5 m, 1,6 m và 1,7 m. Giữ người trong trường nhìn
ít nhất 0,7 giây (ETH cần 2,8 giây) mỗi lượt. Thử thêm lúc đứng yên, đổi hướng, đi gần tường
và khi không có người để xem vật nào bị nhận nhầm.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ros2 run mecanum_social_grid social_check.py --source fused --mode shadow --seconds 30
```

`--source` phải trùng `social_source` đang chạy. `start_web_nav.sh` mặc định `fused`.
Launch riêng `social_depth.launch.py` mặc định `yolo_rgbd`, khi đó bỏ `--source fused`.
Nếu chọn sai, công cụ báo nguồn đang chạy ở dòng cuối.

| Ngưỡng | `yolo_rgbd`, `depth` | `fused` |
|---|---|---|
| Lưới đến quá cũ, tính vào `stale_or_invalid` | 250 ms | 400 ms, bằng giới hạn đầu vào của node |
| Lưới hết hạn trước lưới kế tiếp, tính vào `grid_expirations` | 250 ms | 600 ms, bằng `max_age` của critic |

| Kết quả | Cách đọc |
|---|---|
| `observed` | Mong đợi `true` khi có người đi ngang. Kiểm tra nguồn phát duy nhất, lưới có chi phí và có dự báo chuyển động. |
| `controller_subscribed` | `false` ở shadow, `true` khi ghép MPPI. |
| `moving_frames_by_id` | Số khung có dự báo chuyển động theo ID. Đối chiếu với số người và số lần ra khỏi trường nhìn. |
| `measurement_age_p95_ms` | Chỉ có với `fused`. Tuổi phép đo LiDAR hoặc camera gần nhất của từng người so với stamp lưới. |
| `publish_age_p95_ms`, `age_p95_ms`, `compute_p95_ms` | Tuổi lưới lúc node phát, tuổi lưới lúc công cụ nhận và thời gian xử lý tại node sau khi có TF. |
| `forecast_sources`, `fused_configurations` | Số lượt dự báo bằng `model`, `velocity` hoặc `hold`, và cấu hình E0, E1 hay E2 đang chạy. |
| `grid_expirations`, `continuous_after_first_grid` | Mong đợi 0 và `true`. Nếu lưới cũ hết hạn trước khi có lưới mới, MPPI có lúc chỉ dùng các critic gốc. So sánh `max_between_rgbd_ms`, `max_between_fused_ms` với `max_between_grids_ms` và xem `stale_or_invalid` để tìm đoạn bị gián đoạn. |
| `inference_backends`, `grid_backends` | STGCNN mặc định là `tensorrt`. Khi có người, lưới dùng `cuda`. Lưới rỗng dùng `cpu`. |
| `people.boxes`, `people.poses_odom` | Tổng số lượt nhận diện và lượt có tọa độ 3D. Một người có thể xuất hiện trong nhiều ảnh. |
| `sensor_ages_by_id` | Chỉ có với `fused`. Tuổi LiDAR và camera của từng ID: lần cuối, P95, lớn nhất và số bản tin mà cảm biến đó chưa từng đo người này. |
| `people.fused_people`, `measured_by_lidar`, `measured_by_camera` | Số lượt người bộ hợp nhất gửi cho dự báo, và số lượt được từng cảm biến đo ngay trong bản tin đó. |
| `yolo_p95_ms`, `rgbd_with_tf_p95_ms` | Thời gian nhận diện và tổng xử lý detector gồm depth và TF. Hai giá trị đã lồng nhau. |
| `camera_height_tf_m` | Chỉ có khi dùng `social_source:=depth` và kiểm tra với `--source depth`. |

Khi có màn hình, xem [cấu hình RViz](../ros2/mecanum_social_grid/rviz/social_depth.rviz)
ở terminal đã source. Bật lớp **YOLO + depth** để xem khung người và khoảng
cách. Ảnh debug và raw depth tắt mặc định để tiết kiệm CPU và băng thông. Marker
hiển thị ID, lịch sử, đường dự báo và vùng chiếm chỗ. Lớp Map hiển thị chi phí
tại +0,6 giây. Có thể tắt RViz khi đo tải Jetson.

```bash
rviz2 -d "$(ros2 pkg prefix --share mecanum_social_grid)/rviz/social_depth.rviz"
```

## Ghép chi phí dự báo vào MPPI

Dừng phiên shadow bằng Ctrl+C. Tránh chạy hai driver camera hoặc hai node dự
báo. Trong thư mục repo, dùng lại các đối số map và các lớp bảo vệ của đội.

```bash
bash start_web_nav.sh social_mode:=mppi social_weight:=8.0
```

Vẫn giữ robot đứng yên. Ở terminal B đã source, kiểm tra controller và cho
người đi ngang một lần nữa.

```bash
ros2 param get /controller_server FollowPath.critics
ros2 param get /controller_server FollowPath.SocialGridCritic.cost_weight
ros2 run mecanum_social_grid social_check.py --source fused --mode mppi --seconds 30
```

Tìm `SocialGridCritic`, trọng số 8,0 và `controller_subscribed` bằng `true`.
Khi thực thi FollowPath, log `SocialGridCritic active, weighted spread` xuất
hiện lần đầu có chênh lệch điểm giữa các quỹ đạo. Có thể chưa có log khi đứng yên.
Trọng số 8,0 dùng để thử nghiệm. Đặt `social_weight:=0.0` cho lượt đối chứng
giữ tải AI. Khởi động lại với `bash start_web_nav.sh social_mode:=off` để quay về
mặc định. Không cần sửa YAML gốc.

Với [navigation.launch.py](../ros2/dynamuhsim_navigation/launch/navigation.launch.py)
trực tiếp, thêm cùng các cờ vào lệnh hiện dùng. Cả shadow và mppi mặc định bật
camera. Với driver đang chạy ngoài, đặt `use_camera:=false` khi không bật
depth costmap, traversability hoặc visual odometry. Những tính năng này vẫn có
thể tự mở driver theo logic E09. Bật social riêng không thay đổi các cờ đó.

## Kiểm tra qua ROS bằng dữ liệu đã ghi

Dùng một ROS domain thử nghiệm riêng, không có driver hoặc tiến trình robot.
Bài thử chỉ phát lại RGB, aligned depth, CameraInfo màu và TF. Chạy hai model
GPU trong chế độ shadow, kiểm tra timestamp, lưới và marker. Cờ
`--require-motion` yêu cầu có dự báo chuyển động. Bỏ cờ này khi kiểm tra đoạn
không người. Chỉ dùng đường dẫn bag có trên máy.

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_ros2_ws/install/local_setup.bash
ROS_DOMAIN_ID=120 /usr/bin/python3 ros2/mecanum_social_grid/test/check_rgbd_ros.py \
  --bag "$HOME/bags/school_corridor_roundtrip" --start 190 --seconds 20 --require-motion
```

Với ảnh thử có người, thay đối số từ `--bag` trở đi bằng `--image /path/person.jpg`.
Bài thử dịch ảnh trên mặt phẳng độ sâu giả lập 1,6 m và TF giả lập. Không có
Nav2, goal, lệnh vận tốc hay driver trong hai bài thử này.

## Kiểm tra khi thiếu dự báo

```bash
ros2 topic info -v /camera/camera/color/image_raw
ros2 topic info -v /camera/camera/color/camera_info
ros2 topic info -v /camera/camera/aligned_depth_to_color/image_raw
ros2 topic info -v /perception/human_detections
ros2 topic echo /perception/human_detections --once
ros2 run tf2_ros tf2_echo odom camera_color_optical_frame
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic echo /social/tracks --once
```

Dừng từng lệnh `tf2_echo` bằng Ctrl+C. Kiểm tra mỗi topic chỉ có một nguồn
phát. Với cấu hình mặc định, nguồn ảnh cần cung cấp QoS reliable. Khi có
khung người nhưng thiếu `has_odom_pose`, kiểm tra `depth_m`, `valid_depth_samples`
và TF đúng lúc chụp. Camera đặt thấp có thể chỉ thấy chân nên YOLO bỏ sót.
Khi chạy thử `social_source:=depth`, đổi lệnh đo sang
`ros2 run mecanum_social_grid social_check.py --source depth --mode shadow --seconds 30`.

- [Xử lý hình học](../ros2/mecanum_social_grid/scripts/depth_geometry.py) chỉ
  chạy khi chọn `depth`. [Tracker](../ros2/mecanum_social_grid/scripts/tracking.py)
  dùng Kalman và Hungarian cho cả hai nguồn.
- Khi chưa đủ lịch sử hoặc độ dịch chuyển dưới 8 cm, lưới giữ vị trí hiện tại.
  [Social-STGCNN](../ros2/mecanum_social_grid/scripts/stgcnn_core.py) sinh 12 vị trí
  tương lai. `/social/tracks` chứa cả dự báo thô và cờ `held`. `/social/paths` và
  `/social/slice` hiển thị kết quả dùng trong lưới. `/social/occupancy` là mặt nạ
  bán kính 0,30 m, chỉ phát khi có subscriber.
- `/shadow/grid` hoặc `/social/grid` chứa 13 lớp 120×120 ô, 5 cm/ô. Critic
  nội suy theo vị trí, `step_ns` và tuổi lưới. Chế độ grid chấm đến hết quỹ đạo robot
  hoặc hết dự báo người tùy mốc nào đến trước. Giới hạn tuổi khi phát là
  250 ms (RGB-D/depth) hoặc 400 ms (fused), giới hạn khi chấm là 600 ms.

## Giới hạn trước khi chạy thật

[dimensions.yaml](../ros2/dynamuhsim_description/config/dimensions.yaml) vẫn đặt
`camera_link` 0,170 m và LiDAR 0,240 m. Kiểm lại tâm quang học và mặt quét với
các số đo 0,210 m và 0,230 m trước khi đổi TF. Không thêm TF tĩnh trùng frame.
[Velocity smoother của E09](../ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml)
cho phép trục Y trong chế độ mecanum; chế độ DiffDrive khóa trục Y ở cả MPPI
và smoother. Giữ nguyên các giới hạn hiện có khi so sánh hai chế độ.
Các thử nghiệm offline dùng rosbag và dữ liệu tổng hợp. Cần kiểm tra lại
độ ổn định ID, tải xử lý và khả năng tránh người trên robot đang di chuyển.

Chi phí dự báo không thay thế costmap, Collision Monitor và dừng khẩn cấp.
Node không phát vận tốc. Trước khi cấp quyền điều khiển, kiểm tra quy trình
[Website và CommandOwner](website_ros_integration.md) của đội và thử với vật
mềm trong khu vực trống có giám sát.
