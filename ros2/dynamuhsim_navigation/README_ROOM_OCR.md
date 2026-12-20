# E11: Nhận diện số phòng khi robot di chuyển trên map có sẵn

Robot chạy Navigation trên map đã lưu. Camera D435i đọc biển phòng (ví dụ
`E2.104`), tính vị trí biển trong frame `map`, rồi đưa kết quả vào file phòng
của E10 ([README_ROOMS.md](README_ROOMS.md)):

- **Phòng đã có trong file:** OCR chỉ **xác minh**, không dời goal. RViz hiện
  nhãn `E2.104 OCR 0.32m`: khoảng lệch giữa goal OCR và goal đã lưu.
- **Phòng mới:** OCR tạo **phòng đề xuất** (mũi tên tím, nhãn `E2.104 ?`) với
  goal cách tường 0,8 m, quay mặt vào biển, đã kiểm tra ô trống trên `/map`.
  Robot **không** dùng phòng đề xuất cho tới khi bạn xác nhận.

```
RGB ─► DBNet (ONNX) ─► crop ─► TrOCR (batch) ─► lọc tên phòng (regex + sửa O/0, I/1…)
Depth + CameraInfo + TF tại thời điểm ảnh ─► vị trí biển trong map
   (không có depth: chiếu tia pixel lên /map tới bức tường đầu tiên)
Bỏ phiếu ≥ 3 frame, vị trí biển khớp nhau ≤ 0,8 m ─► goal trước biển ─► room_marker_node
```

## 0. Kiểm tra trước: camera có nhìn thấy biển không?

Camera đặt cao 17 cm và nhìn thẳng ngang (`dynamuhsim_description/config/dimensions.yaml`).
Ảnh màu D435i có góc nhìn dọc khoảng 42°, nên mép trên của ảnh chỉ ngẩng
lên khoảng 21°.

| Tâm biển cao | Robot phải đứng cách tường ít nhất | Chiều rộng biển 15 cm trên ảnh 640×480 |
| --- | --- | --- |
| 1,5 m | ≈ 3,5 m | ≈ 20 px |
| 1,8 m | ≈ 4,2 m | ≈ 17 px |

Chữ cao vài pixel thì không đọc được. Hành lang hẹp còn khiến biển trên tường
bên chỉ được nhìn rất xiên. Đo chiều cao biển thật ở E2 rồi chọn một cách:

1. Nghiêng camera lên trên. Cập nhật `pitch` trong `dimensions.yaml`; giá trị
   âm nghĩa là ngẩng lên, ví dụ `-0.35` ≈ 20°. TF phải đúng góc thật thì vị trí
   biển mới đúng.
2. Tăng độ phân giải ảnh màu. Thử `rgb_camera.color_profile: 1280x720x15`
   trong `dynamuhsim_bringup/config/d435i.yaml`, rồi đo lại E09 và mức USB.
3. Quay robot về phía tường tại các điểm nghi có cửa phòng.

Cách kiểm tra nhanh: ghi bag (mục 4), mở `/camera/camera/color/image_raw`
bằng `rqt_image_view` và xem biển to bao nhiêu pixel.

## 1. Model

Đặt model đúng cấu trúc sau (có thể copy từ thư mục `models/` của repo;
thư mục này đã được thêm vào `.gitignore`):

```bash
mkdir -p ~/.dynamuhsim/models
cp -r ~/DynamuhSim-Hardware/models/room_ocr ~/.dynamuhsim/models/
# ~/.dynamuhsim/models/room_ocr/ch_PP-OCRv4_det_infer.onnx
# ~/.dynamuhsim/models/room_ocr/trocr-base-str/{config.json, pytorch_model.bin, tokenizer.json, ...}
```

Nếu đặt chỗ khác, truyền `model_dir:=/đường/dẫn/room_ocr` khi launch.

## 2. Môi trường Python trên Jetson

Kiểm tra trước (gửi kết quả nếu cần chốt phiên bản):

```bash
cat /etc/nv_tegra_release; python3 --version; free -h
python3 -c "import torch; print(torch.__version__, torch.version.cuda, torch.cuda.is_available())"
```

Tạo venv dùng chung `rclpy`, `cv2`, `numpy` của hệ thống và PyTorch GPU đã cài
theo hướng dẫn NVIDIA cho Jetson:

```bash
python3 -m venv --system-site-packages ~/.dynamuhsim/venvs/room_ocr
source ~/.dynamuhsim/venvs/room_ocr/bin/activate
python -c "import torch; assert torch.cuda.is_available(), 'cần PyTorch GPU cho Jetson trước'"
pip install "numpy<2" transformers safetensors onnxruntime
deactivate
```

- **Không** cài `rapidocr-onnxruntime` và `opencv-python`. Node chạy DBNet
  thẳng bằng `onnxruntime` với cùng tham số RapidOCR. `opencv-python` sẽ đè
  lên cv2/numpy của ROS và có thể làm hỏng `cv_bridge`.
- Nếu `pip` đòi cài một bản `torch` khác, dừng lại. Bản PyTorch GPU của
  Jetson phải giữ nguyên.
- Nếu torch < 2.6, transformers mới từ chối nạp `pytorch_model.bin`. Chuyển
  sang safetensors một lần (có thể làm trên laptop rồi copy sang):

  ```bash
  ~/.dynamuhsim/venvs/room_ocr/bin/python3 \
    ~/dynamuhsim_ros2_ws/install/dynamuhsim_navigation/lib/dynamuhsim_navigation/room_ocr_image.py \
    --export-safetensors ~/.dynamuhsim/models/room_ocr/trocr-base-str
  ```

Launch tự dùng `~/.dynamuhsim/venvs/room_ocr/bin/python3` nếu file này tồn tại.
Có thể đổi bằng `ocr_python:=...`.

Build lại package:

```bash
cd ~/dynamuhsim_ros2_ws
colcon build --base-paths ~/DynamuhSim-Hardware/ros2 --packages-select dynamuhsim_navigation --symlink-install
source install/setup.bash
```

## 3. Đánh giá trên ảnh (không cần robot)

Đặt tên ảnh chứa số phòng đúng, ví dụ `E2.104_xa.jpg` hoặc `e2-105_nghieng.png`.
Ảnh không có phòng thì đặt tên không chứa số phòng, ví dụ `exit_sign.jpg`.

```bash
PY=~/.dynamuhsim/venvs/room_ocr/bin/python3
$PY $(ros2 pkg prefix dynamuhsim_navigation)/lib/dynamuhsim_navigation/room_ocr_image.py \
  ~/e2_photos --resize 640x480 --out /tmp/ocr_vis --repeat 3
```

Script in kết quả từng ảnh, thời gian DBNet/TrOCR trung bình, số ảnh đúng,
sai, bỏ sót và dương tính giả. Ảnh có khung được lưu ở `/tmp/ocr_vis`.
`--resize 640x480` mô phỏng camera robot; bỏ tham số này để xem kết quả trên
ảnh gốc. Thử `--det-limit-type max --det-limit-side-len 640` để DBNet nhanh hơn.

## 4. Chạy trên robot

Chạy Navigation như bình thường, thêm `use_room_ocr:=true`. Launch tự bật
camera, aligned depth và node OCR:

```bash
ros2 launch dynamuhsim_navigation navigation.launch.py \
  map:=$HOME/maps/corridor_new.yaml \
  use_room_ocr:=true allowed_rooms:=E2.101,E2.102,E2.103,E2.104 \
  enable_motor_output:=true auto_authorize_nav:=true
```

- `rooms_file` mặc định là `auto`, tức `corridor_new_rooms.yaml` cạnh map.
  File được tạo nếu chưa có.
- `allowed_rooms` không bắt buộc nhưng nên có. Kết quả đọc lệch 1 ký tự sẽ
  được kéo về phòng có thật gần nhất; phòng ngoài danh sách bị loại.
- `room_ocr_auto_confirm:=true` đưa phòng OCR thẳng vào danh sách goal, bỏ
  qua bước xác nhận. Chỉ dùng khi demo.

Đặt **2D Pose Estimate**, rồi lái robot chậm (hoặc gửi goal) dọc hành lang.
Log node in mỗi 10 s:

```
OCR 1.80 fps | DBNet 210 ms | TrOCR 180 ms/frame | reads 9 | rooms confirmed 2 | pending {'E2.105': 1.5}
Room E2.104 confirmed (3.0 votes, depth): sign=(4.10, 1.70) goal=(4.10, 0.90, -1.57) [ok]
```

Xem trên RViz: `RoomOCRSigns` (chấm hồng = biển vừa đọc, kèm số phiếu) và
`SemanticRooms`. Ảnh có khung: `ros2 run rqt_image_view rqt_image_view /room_ocr/debug_image`.
Kết quả thô: `ros2 topic echo /room_ocr/detections`.

### Xác nhận phòng đề xuất

- **RViz:** công cụ **Interact**, chuột phải vào phòng tím, chọn
  **Xác nhận phòng OCR** hoặc **Bỏ đề xuất**.
- **Terminal:**

  ```bash
  ros2 run dynamuhsim_navigation mark_room.py --list
  ros2 run dynamuhsim_navigation mark_room.py --confirm E2.104
  ros2 run dynamuhsim_navigation mark_room.py --reject E2.105
  ```

Sau khi xác nhận, phòng dùng được ngay với `navigate_to_room.py E2.104` hoặc
click trên RViz. Muốn chỉnh goal, tắt Navigation rồi kéo thả bằng
`room_edit.launch.py` (E10, mục 3).

## 5. Thử offline bằng ROS bag

Ghi khi robot đã định vị trên map:

```bash
ros2 bag record -o ~/rosbags/room_e2_test01 \
  /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw \
  /camera/camera/color/camera_info /tf /tf_static /map /amcl_pose
```

Phát lại trên laptop. Ba terminal, cùng `ROS_DOMAIN_ID` riêng:

```bash
ros2 bag play ~/rosbags/room_e2_test01 --clock
```

```bash
ros2 run dynamuhsim_navigation room_marker_node.py --ros-args -p use_sim_time:=true \
  -p rooms_file:=/tmp/bag_rooms.yaml -p mode:=navigate -p create_if_missing:=true
```

```bash
ros2 launch dynamuhsim_navigation room_ocr.launch.py use_sim_time:=true \
  allowed_rooms:=E2.104,E2.105
```

Kết quả nằm trong `/tmp/bag_rooms.yaml`. Dùng cùng một bag để so sánh các
cấu hình trong `config/room_ocr.yaml`.

## 6. Đo tài nguyên trên Jetson

Mở `tegrastats` ở terminal khác và đọc dòng `OCR … fps | DBNet … | TrOCR …`
trong log, lần lượt cho 4 trường hợp: chỉ OCR (`room_ocr.launch.py` + bag),
OCR + Nav2, OCR + E09, OCR + Nav2 + E09. Nếu Nav2 bị chậm, chỉnh theo thứ tự:

| Tham số (`config/room_ocr.yaml`) | Tác dụng |
| --- | --- |
| `max_rate_hz: 1.0` | Giảm tần suất OCR |
| `det_threads: 2` | Chừa CPU cho Nav2/E09 |
| `det_limit_type: max`, `det_limit_side_len: 640` | DBNet không phóng to ảnh, nhanh khoảng 2 lần, dễ sót biển nhỏ |
| `max_boxes: 3` | Ít crop cho TrOCR hơn |
| `min_sharpness: 50` | Bỏ crop nhòe (xem giá trị thật trong `/room_ocr/detections` trước) |

Đo trên laptop (CPU, không GPU, ảnh 640×480): DBNet ~175 ms, TrOCR fp32 trên
CPU ~1,3 s/crop. Trên Jetson, TrOCR chạy GPU fp16 nên nhanh hơn nhiều, nhưng
**chưa đo**.

## Xử lý sự cố

| Hiện tượng | Cách xử lý |
| --- | --- |
| `No module named 'torch'` / `transformers` | Node không chạy bằng venv. Kiểm tra `ocr_python:=`. |
| `torch.load` / `weights_only` khi nạp TrOCR | Chuyển sang safetensors (mục 2). |
| `No synchronized camera frames received yet` | Camera chưa bật hoặc chưa có aligned depth. Kiểm tra `ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw`. Có thể thử `use_depth: false`. |
| `No TF map <- camera_color_optical_frame` | Chưa đặt 2D Pose Estimate hoặc AMCL chưa chạy. |
| Đọc ra chữ nhưng `rejected` | Xem `/room_ocr/detections`. Sửa `room_pattern` hoặc thêm `allowed_rooms`. |
| `pending` mãi không đủ phiếu | Biển quá nhỏ hoặc nhòe (xem mục 0), hoặc giảm `min_votes`. |
| `room_marker_node is not running` | Chạy kèm Navigation (`use_room_ocr:=true`) hoặc `room_marker_node.py` (mục 5). |
| Goal `[blocked]` | Không có chỗ trống quanh điểm trước biển. Kiểm tra lại trên RViz trước khi xác nhận. |

Mã nguồn: `dynamuhsim_control/room_ocr.py` (lọc tên, bỏ phiếu, hình học),
`dynamuhsim_control/room_ocr_engine.py` (DBNet + TrOCR),
`scripts/room_ocr_node.py`, `scripts/room_ocr_image.py`,
`config/room_ocr.yaml`, `launch/room_ocr.launch.py`.
