# CHƯƠNG 5. NGHIÊN CỨU VÀ PHÁT TRIỂN PHƯƠNG PHÁP AI, ĐIỀU HƯỚNG ROBOT

> **Ghi chú cho người biên tập (xóa trước khi nộp).**
> Nội dung dưới đây được viết theo mã nguồn và tài liệu của nhánh
> `codex/e09-depth-stgcnn-mppi-roomnum` (commit `6aeeba7`). Các chỗ trong ngoặc
> vuông `[...]` là phần nhánh này **không có dữ liệu**, nhóm cần bổ sung hoặc
> quyết định giữ/bỏ đề mục. Có năm điểm lệch giữa dàn ý cũ và mã nguồn:
>
> 1. Nhánh **không có world Gazebo** (bệnh viện Easy/Medium/Hard). Mọi thử
>    nghiệm của nhánh chạy trên robot thật ở hành lang trường, rosbag và dữ liệu
>    tổng hợp.
> 2. Nhánh **không huấn luyện mô hình** và không có tập dữ liệu gán nhãn. YOLO26n và
>    Social-STGCNN được dùng ở dạng checkpoint có sẵn.
> 3. Nhánh **không có RL và không có World Model học được**. Bộ dự báo chuyển động
>    là Social-STGCNN; bộ điều khiển là MPPI (tối ưu dựa trên lấy mẫu, không phải RL).
> 4. Nhận diện biển phòng **không dùng YOLO**: Jetson chụp ảnh, server Website chạy
>    OCR **DBNet + TrOCR**. Đề nghị đổi tên mục 5.2.6.
> 5. Nhánh **không có cấu hình DWB**. Các phương án đối chứng có sẵn là các chế độ
>    `social_mode` của MPPI và hai kiểu truyền động.
>
> Hình được sinh bằng `python3 docs/report_ch5/make_figures_ch5.py` và lưu ở
> `docs/report_ch5/figures/`. Vị trí từng hình ghi trong khung **[HÌNH]**.

---

## 5.1. Môi trường nghiên cứu và dữ liệu

### 5.1.1. Môi trường thực nghiệm

**Về cấu hình bệnh viện Easy, Medium và Hard.** Theo nhật ký dự án, nhóm từng
xây dựng một môi trường bệnh viện mô phỏng có hành lang rộng 5 m, cửa rộng 1,2 m,
tường cao 2,5 m và 10 phòng mỗi bên, với người di chuyển, vật cản đứng yên và vật
thể khác. Nhánh `codex/e09-depth-stgcnn-mppi-roomnum` không chứa file world, mô
hình actor hay launch Gazebo, nên các kết quả trong chương này không đến từ môi
trường đó. [Nếu giữ phần mô phỏng, bổ sung tên branch chứa world, ảnh
Gazebo/RViz từng mức và bảng actor theo mẫu Bảng 5.2.]

**Môi trường thực tế dùng trong nhánh.** Phương pháp được phát triển và kiểm
tra trên robot mecanum DynamuhSim (Jetson Orin Nano, RealSense D435i, RPLIDAR C1,
ESP32-S3) tại các khu vực sau:

*Bảng 5.1. Bản đồ và dữ liệu dùng trong thử nghiệm*

| Tên | Loại | Thông số | Mục đích |
|---|---|---|---|
| `school_corridor_v2` | Bản đồ SLAM 2D | 1066 × 647 ô, 0,030 m/ô, gốc (−0,475; −13,453). Hành lang chính khoảng 26,3 m và một nhánh hành lang nhỏ bên phải | Chạy Nav2 tự hành, kiểm tra costmap RGB-D |
| `school_corridor_v2_keepout` | Mặt nạ keepout nhị phân 0/255 | Vùng được phép 8,43 % ảnh. Chặn lan can, cửa hở và cầu thang, có đệm 15–20 cm | Không cho robot vào vùng nguy hiểm |
| `corridor_ktx109` | Bản đồ SLAM 2D | Bản đồ mặc định của `start_social_demo.sh` | Demo nhận diện, dự báo người và MPPI |
| `e2_tang1_01` (+ `_rooms.yaml`) | Bản đồ và điểm phòng | Điểm phòng gồm `x, y, yaw` trong frame `map` | Điều hướng tới phòng, chụp biển số |
| `school_corridor_roundtrip` | Rosbag | RGB, depth đã căn chỉnh, CameraInfo, TF | Kiểm tra offline YOLO → STGCNN → lưới chi phí |
| `crossing`, `turning`, `standing` | Kịch bản tổng hợp | Quỹ đạo XY sinh trong `demo_node.py` | Trình diễn dự báo khi không có robot |

**[HÌNH 5.1 – đặt cuối mục 5.1.1]** Bản đồ `school_corridor_v2`, vùng keepout và
điểm phòng. Chạy trên Jetson (nơi có file bản đồ):

```bash
python3 docs/report_ch5/make_figures_ch5.py \
  --map ~/maps/school_corridor_v2.yaml --keepout ~/maps/school_corridor_v2_keepout.yaml
# Bản đồ có điểm phòng:
python3 docs/report_ch5/make_figures_ch5.py \
  --map ~/maps/e2_tang1_01.yaml --rooms ~/maps/e2_tang1_01_rooms.yaml
```

*Hình 5.1. Bản đồ hành lang `school_corridor_v2` cùng vùng keepout (cam) và các điểm phòng (xanh).*

Ngoài hình vẽ từ script, nên chụp thêm **ảnh thực tế hành lang** và **ảnh RViz**
khi robot đang chạy (`bash start_social_demo.sh`, chế độ nhìn từ trên xuống).

*Bảng 5.2. Kịch bản thử nghiệm với người (mẫu)*

| Kịch bản | Người / vật cản | Điều kiện bắt đầu | Điều kiện kết thúc |
|---|---|---|---|
| Người đi ngang trước camera (robot đứng yên) | 1 người, cách 1,5 / 1,6 / 1,7 m, giữ trong khung hình ≥ 0,7 s | `social_mode:=shadow`, motor tắt | Hết 30 s của `social_check.py` |
| Người đứng yên, đổi hướng, đi sát tường | 1 người | Như trên | Như trên |
| Không có người | 0 | Như trên | Kiểm tra nhận nhầm vật |
| Robot đi tới goal, người cắt ngang | 1 người | `--navigate`, `social_mode:=mppi` | `SUCCEEDED`, hủy goal hoặc dừng an toàn |
| [Bổ sung kịch bản đông người nếu có số liệu] | | | |

### 5.1.2. Dữ liệu và mô hình được sử dụng

Nhánh không có bước huấn luyện, gán nhãn hay chia tập train/validation/test. Hai
mô hình học sâu được dùng ở dạng checkpoint có sẵn:

*Bảng 5.3. Mô hình được sử dụng*

| Mô hình | Nguồn | Đầu vào → đầu ra | Ghi chú |
|---|---|---|---|
| YOLO26n | ONNX của nhóm (`yolo26n.onnx`), huấn luyện sẵn trên COCO (80 lớp) | `images [1,3,640,640]` → `output0 [1,84,8400]` | Chỉ dùng lớp 0 `person` |
| Social-STGCNN "Full52" | `ros2/mecanum_social_grid/model/stgcnn.onnx`, kiến trúc của Mohamed và cộng sự (CVPR 2020), giấy phép MIT | `v [1,2,8,N]`, `a [8,N,N]` → `params [1,5,12,N]` | Kiểm tra SHA-256 `365263…aeaced` khi nạp |

**Lưu ý về dữ liệu huấn luyện của Social-STGCNN.** Bài báo gốc huấn luyện trên
ETH/UCY với bước 0,4 s (8 quan sát = 3,2 s, 12 dự báo = 4,8 s). Mã nguồn của nhánh
lại cấp lịch sử bước **0,1 s**, đơn vị **decimet**, và chú thích rằng hàm dựng đồ
thị khớp với `seq_to_graph` lúc huấn luyện. Như vậy checkpoint "Full52" nhiều khả năng đã được
huấn luyện lại hoặc chuyển đổi cho bước 0,1 s. [Nhóm AI cần xác nhận: tập dữ
liệu, cách chia tập, số epoch và ADE/FDE của checkpoint Full52. Nếu không có,
ghi rõ đây là checkpoint bên ngoài, chưa được đánh giá trên dữ liệu của dự án.]

**Dữ liệu đánh giá trong nhánh:**

- **Rosbag `school_corridor_roundtrip`**, đoạn từ giây 190, dài 20 s, phát lại
  ở chế độ shadow. Một lượt đo ghi nhận 442 lượt phát hiện người, 439 vị trí hợp
  lệ trong `odom`, 196 lưới khớp timestamp và 82 khung có dự báo chuyển động. Số
  liệu thay đổi giữa các lần phát lại.
- **Ảnh thử có người.** Ảnh được đặt lên một mặt phẳng depth giả lập ở 1,6 m với TF giả lập
  (`check_rgbd_ros.py --image`).
- **Quỹ đạo tổng hợp** trong bộ kiểm tra `check_forecast.py`, `check_gpu.py`
  (1–12 track, thay đổi số track liên tục, người đứng yên).
- **Camera thật** qua `social_check.py --seconds 30` theo kịch bản Bảng 5.2.

### 5.1.3. Tiền xử lý dữ liệu khi suy luận

Vì không huấn luyện, nhánh không có bước làm giàu dữ liệu (augmentation). Tiền
xử lý tập trung vào việc đưa dữ liệu cảm biến về đúng định dạng và đúng thời
điểm trước khi vào mô hình:

1. **Đồng bộ cảm biến.** Ảnh RGB8, depth Z16 đã căn chỉnh theo ảnh màu và
   CameraInfo màu (640×480, 15 FPS) được ghép bằng `ApproximateTime` với độ lệch
   tối đa 40 ms, QoS reliable. Node tự bật `align_depth.enable` nếu driver đang tắt.
2. **Ảnh vào YOLO.** Một kernel CUDA đọc RGB8 từ vùng nhớ mapped, thêm padding
   letterbox từ 640×480 lên 640×640, chuyển sang NCHW và chuẩn hóa thẳng vào tensor
   GPU.
3. **Depth của người.** Mục 5.2.2 trình bày cách lấy depth trong vùng thân người. Tọa độ
   được deproject theo mô hình pinhole rồi đổi sang `odom` bằng TF tại đúng
   `header.stamp` của ảnh (timeout 0,06 s).
4. **Lọc quan sát.** Tracker chỉ nhận tọa độ hữu hạn, có depth và có TF; bỏ ảnh
   cũ, sai frame hoặc trùng timestamp; giữ tối đa 12 người gần robot nhất.
5. **Chuẩn hóa chuỗi thời gian.** Mỗi track được nội suy tuyến tính về 8 mốc
   −0,7; −0,6; …; 0 s theo timestamp ảnh. Track phải có mẫu tại đúng thời điểm
   hiện tại và phủ đủ 0,7 s.
6. **Dựng đồ thị.** Vận tốc được tính bằng sai phân vị trí, nhân 10 (đổi sang
   decimet/bước). Ma trận kề có trọng số $a_{ij} = 1/\lVert v_i - v_j\rVert$, cộng
   ma trận đơn vị, rồi chuẩn hóa đối xứng (Mục 5.2.3).

**Kiểm soát rò rỉ dữ liệu.** Vì không huấn luyện, rủi ro rò rỉ nằm ở khâu **tinh
chỉnh tham số**: ngưỡng depth, trọng số critic và giới hạn tốc độ đã được chỉnh
trên chính hành lang trường và bag `school_corridor_roundtrip`. Khi báo cáo kết
quả, nên tách lượt chỉnh tham số và lượt đánh giá: dùng một bag hoặc một buổi
chạy khác (người khác, giờ khác, hướng đi khác) chỉ để đánh giá. [Bổ sung danh
sách lượt dùng để chỉnh và lượt dùng để đánh giá.]

---

## 5.2. Thiết kế phương pháp AI và điều hướng chủ động

### 5.2.1. Kiến trúc pipeline nhận thức và dự đoán

Pipeline gồm ba tầng chạy song song với Nav2 trên Jetson Orin Nano:

1. **Nhận thức.** YOLO26n (TensorRT FP16) phát hiện người trên ảnh RGB. Khối
   `HumanLocalizer` lấy depth trong khung người và trả về vị trí 3D trong `odom`.
   Song song, gói `dynamuhsim_perception` theo dõi vật thể động từ LiDAR (E09.1–E09.2).
2. **Dự báo.** Tracker Kalman + Hungarian gán ID, Social-STGCNN dự báo 12 vị trí
   tương lai (1,2 s). Kernel CUDA chuyển dự báo thành lưới chi phí theo thời gian
   `TimedGrid`.
3. **Điều khiển.** MPPI của Nav2 chấm điểm quỹ đạo bằng 8 critic nền và critic
   mới `SocialGridCritic`. Lệnh vận tốc tiếp tục đi qua các lớp an toàn trước khi
   tới firmware.

**[HÌNH 5.2 – đặt sau đoạn trên]** `figures/H5_02_pipeline_ai_dieu_huong.png`

*Hình 5.2. Kiến trúc pipeline nhận thức – dự báo – điều khiển trên Jetson Orin Nano.*

*Bảng 5.4. Giao tiếp ROS 2 giữa các khối*

| Topic | Kiểu | QoS | Ý nghĩa |
|---|---|---|---|
| `/perception/human_detections` | `HumanDetectionArray` | reliable, depth 2 | Bbox, confidence, `position_odom`, `depth_m`, `valid_depth_samples` |
| `/perception/tracked_objects` | `TrackedObjectArray` | reliable, depth 5 | Vật thể LiDAR: vị trí, vận tốc, hiệp phương sai, STATIC/DYNAMIC |
| `/social/grid` (`/shadow/grid`) | `TimedGrid` | best effort, depth 1 | 13 lớp chi phí 120×120 ô, frame `odom` |
| `/social/tracks` | `String` (JSON) | depth 1 | Lịch sử, dự báo thô, cờ `held`, backend |
| `/social/paths`, `/social/slice` | `MarkerArray`, `OccupancyGrid` | depth 1 | Hiển thị RViz, lát +0,6 s |
| `/social/occupancy` | `TimedGrid` | best effort | Mặt nạ bán kính 0,30 m, chỉ phát khi có subscriber |

Ba chế độ `social_mode` cho phép đối chứng: `off` (Nav2 nền, không chạy node dự
báo), `shadow` (chạy và hiển thị AI nhưng MPPI không nhận lưới), `mppi` (thêm
`SocialGridCritic`). Nguồn quan sát chọn bằng `social_source`: `yolo_rgbd`
(mặc định) hoặc `depth` (phân cụm hình học, dùng để đối chứng). Hệ thống không tự đổi nguồn khi
gặp lỗi.

### 5.2.2. Phát hiện người từ camera chiều sâu

**Phát hiện 2D.** Engine `yolo26n_fp16.engine` được build bằng
`trtexec --fp16 --memPoolSize=workspace:2048M` và chạy bằng TensorRT 10 C++
(`enqueueV3`, CUDA Graph). Đầu ra được giải mã rồi lọc NMS với ngưỡng tin cậy 0,45
và IoU 0,45, chỉ giữ lớp `person`. Node chạy luồng worker bất đồng bộ với **một
slot khung mới nhất**: khung đến khi đang bận sẽ thay khung cũ, không xếp hàng.
Nhờ vậy độ trễ không tích lũy.

**Ước lượng khoảng cách chống "nhảy" sang tường phía sau.** Depth trong cả bbox
thường lẫn nền. Khối `HumanLocalizer` xử lý như sau:

1. Lấy ROI ở **vùng thân**: rộng 45 % bbox, theo chiều dọc từ 18 % đến 68 %
   chiều cao bbox, bước lấy mẫu 2 px.
2. Giữ các mẫu trong khoảng [0,25; 8,0] m.
3. Lấy quantile 0,20 làm mốc tiền cảnh, giữ các mẫu trong dải +0,45 m phía sau mốc.
4. Lọc ngoại lai theo MAD (2,5σ, nửa độ rộng tối thiểu 0,15 m). Cần ít nhất 12
   mẫu hợp lệ.
5. Lấy median làm độ sâu $Z$, deproject theo CameraInfo màu:
   $X = (u - c_x)Z/f_x,\; Y = (v - c_y)Z/f_y$. Sau đó biến đổi sang `odom`.

Khi có phát hiện nhưng không có vị trí 3D hợp lệ, node bỏ cả khung để tránh đưa
vị trí sai vào tracker.

**[HÌNH 5.3 – đặt sau danh sách bước trên]** `figures/H5_03_roi_depth_nguoi.png`
(hình minh họa với dữ liệu tổng hợp, đã ghi chú trên hình).

*Hình 5.3. (a) Vùng lấy mẫu depth trong bbox; (b) tách cụm người khỏi tường phía sau.*

**[ẢNH CHỤP – đặt cạnh Hình 5.3]** Ảnh debug thật của detector (khung người và
khoảng cách). Bật lớp **YOLO + depth** trong RViz của `start_social_demo.sh` hoặc:

```bash
ros2 run rqt_image_view rqt_image_view /perception/human_debug_image
```

**Theo dõi vật thể từ LiDAR (bổ trợ).** Gói `dynamuhsim_perception` khử méo scan
theo chuyển động robot (deskew bằng TF `odom → base_footprint` tại đầu, giữa và
cuối scan). Gói dùng lưới chiếm chỗ lăn 128×128 ô (0,15 m) để loại nền tĩnh,
phân cụm Euclid thích ứng theo khoảng cách, lọc tường phẳng bằng PCA và gộp hai
chân người (≤ 0,40 m). Tracker Kalman vận tốc không đổi dùng cổng Mahalanobis
$\chi^2 = 18{,}42$ và gán Hungarian, phân loại vật thể UNKNOWN / STATIC / DYNAMIC
(vào DYNAMIC khi tốc độ ≥ 0,14 m/s, ra khi ≤ 0,07 m/s).

*Bảng 5.5. Kết quả kiểm chứng khối phát hiện*

| Phép đo | Kết quả |
|---|---|
| Unit test `dynamuhsim_perception` (GTest) | 21/21 đạt |
| `trtexec` YOLO26n FP16 | 253,4 qps; GPU compute median 3,92 ms; host latency median 4,39 ms |
| `human_detector_node` với ảnh test | Suy luận trung bình 8,81 ms (7,55–10,03 ms); tổng xử lý 9,21 ms |
| `human_detector_node` với D435i thật (640×480) | Suy luận 8,13 ms; tổng xử lý 29,66 ms |
| Sau khi chuyển tiền xử lý sang CUDA | CPU time tiền xử lý + YOLO + giải mã: 5,40 → 0,41–0,48 ms |
| Rosbag hành lang (20 s) | YOLO P95 5,34 ms |
| [Độ chính xác phát hiện, sai số khoảng cách so với thước đo] | [Chưa đo trong nhánh] |

**Hạn chế.** Camera D435i đặt ở độ cao 0,21 m. Với người đứng gần, camera có thể
chỉ thấy chân nên YOLO bỏ sót. Chế độ `social_source:=depth` bắt được trường hợp
này nhưng cũng bắt nhầm ghế và xe đẩy.

### 5.2.3. Mô hình dự đoán chuyển động người

> Nhánh không triển khai World Model học được (mô hình học động lực toàn cảnh).
> Vai trò "mô hình thế giới" được chia làm hai phần: **phần tĩnh** là bản đồ và costmap
> (LiDAR, depth voxel, keepout), **phần động** là Social-STGCNN dự báo người dưới dạng
> lưới chi phí có trục thời gian. Đề nghị đổi tên mục thành
> "Mô hình dự đoán chuyển động người" hoặc ghi rõ như trên.

**Tracker và lịch sử quỹ đạo.** Mỗi track là một bộ lọc Kalman vận tốc không đổi
với trạng thái $[x, y, v_x, v_y]$, nhiễu đo $0{,}05^2$ m² và nhiễu gia tốc quá
trình 2,0 m/s². Gán quan sát bằng thuật toán Hungarian trong cổng 0,36 m quanh
vị trí dự đoán. Hệ thống kiểm tra thêm độ dịch so với mẫu trước, tối đa
$0{,}09 + 3{,}0\,\Delta t$ m, để tránh nhảy ID. Mất quan sát quá 0,2 s thì xóa
track và cấp ID mới. Lịch sử gửi vào mô hình **chỉ dùng quan sát thật**; trạng
thái Kalman chỉ dùng để gán quan sát.

**Social-STGCNN.** Mỗi khung, $N$ người có đủ lịch sử tạo thành một đồ thị
không–thời gian. Đặc trưng nút là vận tốc tương đối $v_i^t$ (decimet/bước). Ma
trận kề tại mỗi thời điểm:

$$
a_{ij}^t = \begin{cases} 1/\lVert v_i^t - v_j^t \rVert & i \ne j,\; v_i^t \ne v_j^t \\ 0 & \text{ngược lại}\end{cases},\qquad
\hat A^t = I - D^{-1/2}(A^t + I)D^{-1/2}
$$

Khối ST-GCNN trích đặc trưng tương tác. Khối TXP-CNN ngoại suy theo trục thời
gian, cho 5 tham số phân phối Gauss hai chiều
$(\mu_x, \mu_y, \sigma_x, \sigma_y, \rho)$ cho 12 bước tới. Hệ thống chỉ dùng giá
trị trung bình: vị trí tương lai là vị trí hiện tại cộng dồn $\mu$, chia 10 để
đổi về mét. Phương sai **chưa** được dùng. Đĩa 0,30 m trên RViz là bán kính
chiếm chỗ, không phải khoảng tin cậy.

**Xử lý trường hợp đặc biệt.**

- Track mới chưa đủ 0,7 s: giữ ở vị trí hiện tại cho cả 13 lớp.
- Người gần như đứng yên (biên độ lịch sử < 8 cm): cờ `held`, không vẽ quỹ đạo giả.
- Không có người: phát lưới 0. **Chi phí 0 không có nghĩa là vùng trống**; costmap
  và Collision Monitor vẫn chịu trách nhiệm an toàn.

**Từ dự báo sang lưới chi phí.** Lưới `TimedGrid` gồm 13 lớp ứng với
+0,0; +0,1; …; +1,2 s, kích thước 120×120 ô, độ phân giải 0,05 m (cửa sổ 6×6 m quanh
robot) trong frame `odom`. Với mỗi ô và mỗi lát thời gian $k$, lấy khoảng cách $d$
tới tâm người dự báo gần nhất:

$$c_k(x, y) = \operatorname{round}\!\left(100\,\exp\!\left(-\frac{d^2}{2\sigma^2}\right)\right),\quad \sigma = 0{,}45\ \text{m}$$

Kernel `raster.cu` chạy một thread cho mỗi ô, cùng CUDA stream với STGCNN. Bước
self-test đối chiếu kết quả với NumPy (mặt nạ giống hệt, chi phí lệch tối đa 1/100).

**[HÌNH 5.4 – đặt sau đoạn mô tả Social-STGCNN]** `figures/H5_04_stgcnn_vao_ra.png`

*Hình 5.4. Luồng dữ liệu vào – ra của Social-STGCNN.*

**[HÌNH 5.5 – đặt sau công thức lưới chi phí]** `figures/H5_05_du_bao_va_luoi_chi_phi.png`

*Hình 5.5. Hai người cắt ngang trước robot: lịch sử 0,7 s, dự báo 1,2 s và lát chi phí +0,6 s.*

> Hình 5.5 chỉ dùng **model thật** khi chạy script bằng Python có `onnxruntime`,
> ví dụ trên Jetson:
> `~/.local/share/dynamuhsim/stgcnn-venv/bin/python docs/report_ch5/make_figures_ch5.py`.
> Nếu thiếu `onnxruntime`, tiêu đề hình ghi "MINH HỌA: vận tốc không đổi". Không
> dùng bản này làm kết quả mô hình.

**[ẢNH CHỤP – đặt cạnh Hình 5.5]** RViz trên dữ liệu thật: đường xám (lịch sử),
chấm xanh + ID, đường cam (dự báo), nhãn +0,3/+0,6/+0,9/+1,2 s:

```bash
bash start_social_demo.sh                       # camera thật, motor tắt
bash start_social_demo.sh --synthetic scenario:=crossing   # không cần robot
```

[Bổ sung ADE/FDE của Full52 trên dữ liệu của nhóm, nếu có.]

### 5.2.4. Tích hợp dự báo vào bộ điều khiển MPPI

> Nhánh không có thành phần học tăng cường (RL). MPPI là phương pháp điều khiển
> dự báo dựa trên lấy mẫu, không học chính sách. Nếu dàn ý bắt buộc có RL, chỉ
> nên đưa vào mục "Hướng phát triển". Đề nghị đổi tên mục thành
> "Tích hợp dự báo vào bộ điều khiển MPPI".

**Nguyên lý MPPI.** Ở mỗi chu kỳ 20 Hz, MPPI lấy $B$ chuỗi điều khiển bằng
cách cộng nhiễu Gauss vào chuỗi tối ưu trước đó. Mỗi chuỗi được mô phỏng qua mô
hình chuyển động trong $T$ bước để tạo quỹ đạo. Tổng chi phí $J_b$ cộng từ các
critic, và chuỗi mới là trung bình có trọng số:

$$
w_b = \frac{\exp\!\big(-(J_b - J_{\min})/\lambda\big)}{\sum_{b'} \exp\!\big(-(J_{b'} - J_{\min})/\lambda\big)},\qquad
u^* = \sum_b w_b\, u_b
$$

*Bảng 5.6. Tham số MPPI (`nav2_mecanum.yaml`)*

| Tham số | Giá trị | Tham số | Giá trị |
|---|---|---|---|
| `batch_size` $B$ | 400 | `time_steps` × `model_dt` | 35 × 0,05 s = 1,75 s |
| `iteration_count` | 2 | `temperature` $\lambda$ / `gamma` | 0,3 / 0,015 |
| `vx_std`, `vy_std`, `wz_std` | 0,22; 0,12; 0,45 | `vx` | −0,18 … 0,28 m/s |
| `vy_max`, `wz_max` | 0,20 m/s; 1,0 rad/s | Gia tốc `ax`, `ay`, `az` | 2,5; 1,5; 4,0 |
| `motion_model` | `Omni` (mecanum) / `DiffDrive` | Tần số controller | 20 Hz |

*Bảng 5.7. Các critic và trọng số*

| Critic | Trọng số | Vai trò |
|---|---|---|
| PathFollowCritic | 16,0 | Bám theo điểm xa trên đường toàn cục |
| GoalCritic | 8,0 | Kéo về đích khi còn ≤ 1,4 m |
| PathAlignCritic | 5,0 | Giữ quỹ đạo sát đường đi |
| PreferForwardCritic | 5,0 | Ưu tiên đi tiến |
| ConstraintCritic | 4,0 | Phạt vi phạm giới hạn vận tốc |
| CostCritic | 4,0 | Chi phí costmap theo footprint, va chạm = 10⁶ |
| GoalAngleCritic, PathAngleCritic | 3,0; 3,0 | Hướng tại đích và hướng theo đường |
| **SocialGridCritic** (mới) | **6,0** (chỉ khi `social_mode:=mppi`) | Chi phí vùng người sắp đi qua |

**SocialGridCritic.** Plugin C++ (`ros2/mecanum_social_grid/src/critic.cpp`) nhận
`/social/grid` (QoS best effort, hàng đợi 1) và lưu con trỏ lưới mới nhất bằng
phép gán nguyên tử, không khóa luồng điều khiển. Gọi $a$ là tuổi lưới (thời gian
từ lúc chụp ảnh đến lúc chấm điểm). Với quỹ đạo $b$ và bước $s$, thời điểm dự
báo tương ứng là $\tau_s = a + s\,\Delta t$. Critic chỉ xét $K$ bước đầu sao cho
$\tau_s \le 1{,}2$ s:

$$
J_b^{\text{social}} = w \cdot \frac{1}{K}\sum_{s=1}^{K} \tilde c\big(x_{b,s},\, y_{b,s},\, \tau_s\big)
$$

trong đó $\tilde c$ nội suy song tuyến theo không gian giữa tâm các ô và nội suy
tuyến tính giữa hai lát thời gian kề nhau. Nhờ vậy quỹ đạo bị phạt khi robot ở
đúng **nơi người sẽ có mặt tại thời điểm đó**, thay vì nơi người đang đứng.
Critic bỏ lưới sai frame (khác `odom`), lưới không hợp lệ hoặc quá 250 ms. Khi đó
MPPI tiếp tục bằng các critic nền và ghi cảnh báo. Phần rollout sau 1,2 s chỉ do
critic nền chấm điểm.

**[HÌNH 5.6 – đặt sau công thức $J^{\text{social}}$]** `figures/H5_06_ham_chi_phi_social_mppi.png`

*Hình 5.6. (a) Chi phí một lát theo khoảng cách; (b) số bước rollout chịu chi phí social theo tuổi lưới.*

**Tích hợp vào Nav2.** Hàm `add_social_critic()` sửa cấu hình lúc launch,
không sửa YAML gốc. Hàm kiểm tra `local_costmap` dùng `odom`/`base_footprint`,
FollowPath là MPPI `Omni`/`DiffDrive` và vẫn còn critic vật cản. Sau đó hàm
thêm `SocialGridCritic` với `max_age = 0,25 s`. Với `drive_mode:=diff_drive`,
`apply_strafe_policy()` đặt `vy_max`, `vy_std`, `ay` về 0 ở cả MPPI và velocity
smoother. Kiểm tra critic đã hoạt động:

```bash
ros2 param get /controller_server FollowPath.critics
ros2 run mecanum_social_grid social_check.py --mode mppi --seconds 30
```

**[ẢNH CHỤP – mục 5.2.4]** RViz khi robot thực thi FollowPath: đường toàn cục
(xanh lá), `/optimal_trajectory` (tím) và các quỹ đạo ứng viên `/trajectories`
cạnh vùng chi phí cam (`bash start_social_demo.sh --navigate`).

### 5.2.5. Chiến lược tránh va chạm và nhường đường chủ động

Robot tránh người theo hai lớp có vai trò khác nhau:

**Lớp chủ động (ảnh hưởng việc chọn quỹ đạo).** Chi phí social làm các quỹ đạo
cắt qua vị trí tương lai của người có chi phí cao hơn. MPPI có xu hướng chọn quỹ đạo
**đi vòng sau lưng người, giảm tốc hoặc chờ** khi mọi quỹ đạo đi trước đều đắt.
Với `drive_mode:=mecanum`, robot còn có thể dịch ngang (|vy| ≤ 0,20 m/s) để
nhường lối mà không xoay thân. Hành vi nhường đường **tự hình thành** từ hàm chi
phí. Nhánh không có máy trạng thái "dừng chờ người đi qua" riêng.

**Lớp bảo vệ (chặn lệnh, không phụ thuộc AI).** Lệnh vận tốc đi qua chuỗi:

1. **Costmap và CostCritic.** Vật cản từ LiDAR và depth voxel D435i, inflation
   0,22 m, footprint 0,255 × 0,220 m cộng padding 0,02 m. Vùng keepout chặn cầu
   thang và lan can.
2. **Velocity smoother**: giới hạn vận tốc và gia tốc theo trục.
3. **`cmd_mux` và `CommandOwner`**: mỗi thời điểm chỉ một nguồn lệnh có quyền.
   Quyền được cấp qua lease có thời hạn.
4. **Kiểm tra mặt sàn (traversability safety)**. Dùng depth D435i (≤ 10 Hz) tạo
   lưới bằng chứng mặt sàn từ −0,60 đến +2,40 m theo thân robot, nhớ tối đa 2,5 s.
   Chế độ strict dừng robot khi gặp `GROUND_UNKNOWN`, `EDGE_DETECTED`,
   `SENSOR_LOST` hoặc `ODOMETRY_LOST`.
5. **Collision Monitor**: đa giác footprint kiểu `approach`, giảm tốc để không
   chạm vật cản trong 0,35 s tới (LiDAR, ít nhất 8 điểm).

**[HÌNH 5.7 – đặt sau danh sách trên]** `figures/H5_07_chuoi_lenh_an_toan.png`

*Hình 5.7. Chuỗi lệnh vận tốc từ MPPI tới firmware và các lớp chặn an toàn.*

Ở chế độ demo trên sàn phẳng đã kiểm tra (`flat_floor_demo:=true`), giới hạn tốc
độ trước lớp bảo vệ là: mecanum 0,22 m/s tiến, 0,12 m/s lùi, 0,15 m/s ngang;
DiffDrive 0,16 m/s tiến, 0,10 m/s lùi.

**Giới hạn đã biết.** Vật xuất hiện trong vùng mù của cả camera và LiDAR vẫn có
thể không được phát hiện. Camera thấp có thể bỏ sót thân người; LiDAR có thể bỏ
sót vật thấp hơn mặt quét. Các bài thử phần mềm chưa xác nhận khoảng dừng thực
tế. [Bổ sung kết quả đo: khoảng cách nhỏ nhất robot–người, số lần Collision
Monitor can thiệp, thời gian tới đích. Xem Bảng 5.9.]

### 5.2.6. Nhận diện biển phòng và xác minh đích

> Đề nghị đổi tên mục thành **"Nhận diện biển số phòng bằng OCR và xác minh
> đích"**. Nhánh không dùng YOLO cho biển phòng.

**Bản đồ ngữ nghĩa phòng.** Trong lúc SLAM, người vận hành đưa robot tới trước
cửa, xoay webcam hướng vào biển số rồi nhập tên phòng vào `mark_room.py`. Pose
`map → base_footprint` được lưu vào `<tên_map>_rooms.yaml` dưới dạng `x, y, yaw`.
Tên phòng dài 1–32 ký tự, ví dụ `E2.104`. Sau khi SLAM khép vòng, các điểm được
soát và kéo lại trong RViz (`room_edit.launch.py`). Khi điều hướng, launch kiểm
tra trường `map` và `frame_id` của file phòng. Danh sách phòng được phát trên
`/semantic_map/rooms`.

**Điều hướng tới phòng.** `navigate_to_room.py E2.104` (hoặc bấm marker trong
RViz) gửi goal `NavigateToPose` tới pose đã lưu.

**Chụp và gửi ảnh.** `goal_snapshot_node` theo dõi
`/navigate_to_pose/_action/status`. Mỗi goal chuyển sang `SUCCEEDED` kích hoạt
đúng một lần chụp, sau 1 s chờ robot đứng yên. Goal bị hủy hoặc lỗi không chụp.
Node tìm webcam USB riêng theo tên V4L2, bỏ qua RealSense và luồng metadata,
chụp một JPEG 640×480 (chất lượng 92) rồi đóng camera. Ảnh và metadata được gửi
`POST` multipart tới server với token Bearer và `Idempotency-Key = capture_id`.
Metadata gồm pose robot trong `map`, tên bản đồ và `expected_room`. Đây là phòng
đã đánh dấu gần nhất trong bán kính 1 m. Ảnh được ghi vào outbox `pending/`
trước khi gửi. Mất mạng hoặc lỗi 5xx thì gửi lại tối đa 3 lần mỗi lượt và thử
lại mỗi 30 s; HTTP 409 nghĩa là server đã có ảnh.

**OCR trên server.** Jetson không chạy OCR. Server Website (repo
`DynamuhSim-Website`, nhánh `feat/roomid-ocr`) dùng **DBNet** để phát hiện vùng chữ
và **TrOCR** để đọc chuỗi ký tự. Robot xác minh đã tới đúng phòng bằng cách so
chuỗi OCR với `expected_room`.

**[HÌNH 5.8 – đặt sau đoạn trên]** `figures/H5_08_luong_nhan_dien_phong.png`

*Hình 5.8. Luồng đánh dấu phòng, điều hướng, chụp ảnh và nhận diện OCR.*

**[ẢNH CHỤP – mục 5.2.6]** (1) RViz với nhãn và mũi tên phòng trên bản đồ;
(2) ảnh JPEG robot chụp được; (3) màn hình **Nhận diện phòng** trên web với kết
quả OCR.

[Bổ sung từ nhóm Website: độ chính xác OCR, thời gian xử lý mỗi ảnh và quy tắc so
khớp với `expected_room`, như so khớp chính xác hay cho phép sai một ký tự.]

---

## 5.3. Thiết kế định vị và điều hướng

### 5.3.1. Xây dựng bản đồ, định vị và TF

**SLAM.** Bản đồ được dựng bằng `slam_toolbox` (chế độ mapping, solver Ceres,
độ phân giải 0,03 m, tầm laser 8 m). Bản đồ chỉ cập nhật sau mỗi 0,12 m hoặc
0,12 rad di chuyển và có bật đóng vòng. Bán kính tìm vòng là 1,5 m. Bản đồ
`school_corridor_20261217_134421` bị lệch 1,5–2 m khi robot quay đầu 180° do
giới hạn này. Bản `school_corridor_v2` quét lại sạch hơn. Nhánh còn giữ các
profile RTAB-Map đa cảm biến (E08) để so sánh nhưng không dùng mặc định.

**Odometry.** `robot_localization` EKF chạy 30 Hz ở chế độ 2D. Bộ lọc lấy $v_x,
v_y, \omega_z$ từ odometry bánh mecanum (`/wheel/odom`) và $\omega_z$ từ IMU
ICM-20948, rồi phát TF `odom → base_footprint` (`odom_source:=wheel_ekf`).

**Định vị trên bản đồ.** AMCL dùng `OmniMotionModel` cho mecanum, mô hình
`likelihood_field`, 500–2000 hạt, 60 tia và cập nhật sau 0,15 m hoặc 0,15 rad.
AMCL phát `map → odom`. Vị trí ban đầu đặt bằng **2D Pose Estimate** trong RViz.

**Costmap.**

- `local_costmap`: cửa sổ lăn 3 × 3 m trong `odom`, 0,03 m/ô. Gồm lớp vật cản
  LiDAR và depth (`/camera/obstacles_cloud`, `/camera/clearing_cloud`), voxel
  layer và inflation 0,22 m.
- `global_costmap`: static layer, obstacle layer (LiDAR + depth) và inflation
  0,22 m, cộng keepout filter.
- Planner NavFn A* (`allow_unknown: false`, tolerance 0,25 m).

**Hệ tọa độ.** Gốc `base_link` nằm tại tâm hình học bốn bánh (REP-103: +X tiến,
+Y trái, +Z lên). Các vị trí lắp cảm biến lấy từ `dimensions.yaml`.

**[HÌNH 5.9 – đặt sau đoạn hệ tọa độ]** `figures/H5_09_cay_tf.png`

*Hình 5.9. Cây TF của robot và nút phát từng phép biến đổi.*

**[ẢNH CHỤP – mục 5.3.1]** Cây TF thật để đối chiếu:
`ros2 run tf2_tools view_frames` (đã có bản 20/11/2026 ở
`docs/e02_2_e02_3/frames_2026-11-20_22.06.26.pdf`). Bản đồ thực nghiệm xem
Hình 5.1.

[Cần kiểm tra: `dimensions.yaml` đặt mặt quét LiDAR ở 0,240 m, trong khi số đo
trên xe demo là 0,230 m. Ghi rõ giá trị dùng khi chạy thử nghiệm.]

### 5.3.2. Thiết lập bộ điều khiển và phương pháp đối chứng

Nhánh dùng **một bộ điều khiển là MPPI** và đánh giá AI bằng cách bật/tắt thành
phần social trên cùng cấu hình. Nhánh không có file cấu hình DWB, nên mọi so
sánh với DWB phải chạy từ branch khác. [Nếu cần, bổ sung cấu hình DWB và kết quả
tương ứng.]

*Bảng 5.8. Các cấu hình đối chứng có trong nhánh*

| Cấu hình | Lệnh | Khác biệt |
|---|---|---|
| B0 – MPPI nền | `social_mode:=off` | Không chạy node dự báo |
| B1 – MPPI + tải AI | `social_mode:=shadow` | Chạy YOLO + STGCNN, MPPI không nhận lưới; đo ảnh hưởng tải tính toán |
| B2 – trọng số 0 | `social_mode:=mppi social_weight:=0.0` | Critic có mặt nhưng không đóng góp |
| **P – đề xuất** | `social_mode:=mppi social_weight:=6.0` | MPPI + SocialGridCritic |
| Biến thể truyền động | `drive_mode:=mecanum` / `diff_drive` | MPPI `Omni` hoặc `DiffDrive` (khóa trục Y) |

**Điều kiện so sánh công bằng.**

- Cùng bản đồ, keepout, điểm xuất phát và goal; cùng pose khởi tạo AMCL.
- Cùng giới hạn tốc độ và cùng các lớp bảo vệ (depth costmap, traversability,
  Collision Monitor), kể cả khi `social_mode:=off`. `start_social_demo.sh` bật
  sẵn các lớp này cho mọi chế độ.
- Cùng kịch bản người: quãng đường, tốc độ và thời điểm xuất phát so với robot.
  Nên dùng vạch dán sàn và đồng hồ đếm.
- Chỉ đổi kiểu truyền động khi khởi động lại phiên, không đổi nóng.
- Mỗi cấu hình chạy cùng số lượt, ghi rosbag để tính chỉ số offline.
- Không chạy hai driver camera hoặc hai node dự báo cùng lúc.

*Bảng 5.9. Chỉ số đánh giá đề xuất (mẫu để điền)*

| Chỉ số | B0 | B1 | B2 | P |
|---|---|---|---|---|
| Tỉ lệ tới đích (%) | | | | |
| Thời gian tới đích (s) | | | | |
| Chiều dài quãng đường (m) | | | | |
| Khoảng cách nhỏ nhất robot – người (m) | | | | |
| Thời gian ở trong 0,5 m quanh người (s) | | | | |
| Số lần Collision Monitor / safety dừng robot | | | | |
| `grid_expirations` (lưới hết hạn) | — | — | | |

**Kết quả điều hướng đã có (MPPI nền, hành lang `school_corridor_v2`, 17/12/2026).**

*Bảng 5.10. Kết quả chạy tự hành*

| Goal | Hành trình (x, y) | Kết quả |
|---|---|---|
| 1 | 0,16 → 1,42 | Thành công |
| 2 | 1,49 → 0,10 | Thành công |
| 3 | 0,00 → (25,34; −6,31), cuối hành lang nhánh phải | Thành công |
| 4 | (25,35; −6,28) → (0,62; −0,13) | Thất bại tại (21,26; −0,90): `Controller patience exceeded`. Nguyên nhân: IMU rớt bus I2C cùng lúc footprint chạm mép keepout cầu thang. Mép keepout đã được nới ra sau đó |

[Bổ sung kết quả B1, B2, P theo Bảng 5.9 khi có.]

### 5.3.3. Triển khai suy luận trên Jetson Orin Nano

*Bảng 5.11. Định dạng và cách triển khai mô hình*

| Mô hình | Định dạng chạy | Cách build | Đặc điểm |
|---|---|---|---|
| YOLO26n | TensorRT engine **FP16**, `~/.dynamuhsim/models/yolo26n_fp16.engine` | `build_yolo_trt_engine.sh` → `trtexec --fp16` trên chính Jetson | C++ `enqueueV3`, CUDA Graph; tiền xử lý bằng kernel CUDA |
| Social-STGCNN | TensorRT engine **FP32**, cache tại `~/.cache/dynamuhsim/stgcnn/` | `setup_social.sh` (Python TensorRT 10) | Profile động N = 1…12 người; CUDA Graph riêng cho từng N; pinned buffer; kiểm tra sai số so với ONNX (rtol/atol = 2·10⁻⁴) |
| Lưới chi phí | Kernel CUDA `raster.cu` | Build cùng gói ROS | Cùng stream với STGCNN; khi không có người, CPU chỉ tạo lưới rỗng |

Engine **không** được commit vì phụ thuộc phiên bản TensorRT và kiến trúc GPU.
Tên engine chứa mã băm model, phiên bản TensorRT và kiến trúc GPU (sm87). Runtime
chỉ nạp engine, không build trong callback và **không âm thầm chuyển sang
CPU**: GPU hoặc engine không sẵn sàng thì node báo lỗi.

**Độ trễ và tài nguyên** (Orin Nano, sm87, TensorRT 10.16.2.10):

*Bảng 5.12. Độ trễ đo được*

| Công đoạn | Kết quả |
|---|---|
| YOLO26n GPU compute (`trtexec`) | median 3,92 ms |
| Tiền xử lý + YOLO + giải mã (CPU time) | 5,40 ms → 0,41–0,48 ms sau khi chuyển sang CUDA |
| Dựng lưới 1 / 4 / 12 người (CPU time) | 2,31 / 3,15 / 5,29 ms → 0,18 / 0,18 / 0,23 ms |
| STGCNN 1 / 4 / 12 người (CPU time mỗi suy luận) | ONNX CPU 0,300 / 0,342 / 0,442 ms; TensorRT 0,248 / 0,268 / 0,316 ms (giảm 18–28 %) |
| Rosbag hành lang (shadow) | YOLO P95 5,34 ms; P95 tuổi lưới khi phát 158,38 ms |
| Ràng buộc của critic | Lưới phải mới hơn 250 ms |

**[HÌNH 5.10 – đặt sau Bảng 5.12]** `figures/H5_10_do_tre_jetson.png`

*Hình 5.10. CPU time các công đoạn trước và sau khi chuyển sang CUDA/TensorRT.*

Các số liệu trên là benchmark từng hàm, **chưa phải tổng tải** khi robot vừa
chạy Nav2 vừa di chuyển. Để giảm tranh chấp CPU với Nav2, OpenCV được giới hạn
1 worker, RViz demo giới hạn 10 FPS, ảnh debug chỉ vẽ khi có người xem và mặt nạ
chiếm chỗ chỉ tính khi có subscriber. Các khâu lấy mẫu depth, TF, tracking, Nav2
và depth costmap vẫn chạy trên CPU. Bộ ghi mẫu bộ nhớ (`*.memory.jsonl` trong
`~/.local/state/dynamuhsim/logs`) lưu MemAvailable, swap, bộ đếm OOM, nhiệt độ,
điện áp và dòng theo boot ID, phục vụ điều tra lần Jetson tự reset ngày
20/12/2026.

[Bổ sung: tổng CPU/GPU/RAM khi chạy đủ stack ở các cấu hình B0, B1 và P. Có
thể ghi bằng `sudo tegrastats --interval 500 --logfile tegra.log` trong lúc chạy
và đưa giá trị trung bình, P95 vào bảng.]

**Kết nối kết quả AI vào ROS 2.** Các node AI **không phát lệnh vận tốc**. Mọi
tác động lên chuyển động đi qua lưới `/social/grid` vào critic của MPPI (Bảng
5.4). Timestamp của ảnh RGB được giữ xuyên suốt từ detector, tracker, lưới tới
critic, nên critic biết chính xác tuổi dự báo và chọn lát thời gian phù hợp cho
từng bước rollout. Kiểm tra end-to-end trên robot dùng `social_check.py`. Các
chỉ số `controller_subscribed`, `age_p95_ms`, `compute_p95_ms` và
`grid_expirations` xác nhận MPPI thực sự nhận lưới mới.

---

### Phụ lục: danh sách hình

| Hình | File | Mục | Nguồn |
|---|---|---|---|
| 5.1 | `H5_01_ban_do_<map>.png` | 5.1.1 | Script + file bản đồ trên Jetson (`--map`) |
| 5.2 | `H5_02_pipeline_ai_dieu_huong.png` | 5.2.1 | Script |
| 5.3 | `H5_03_roi_depth_nguoi.png` | 5.2.2 | Script (minh họa tổng hợp) |
| 5.4 | `H5_04_stgcnn_vao_ra.png` | 5.2.3 | Script |
| 5.5 | `H5_05_du_bao_va_luoi_chi_phi.png` | 5.2.3 | Script (model thật khi có onnxruntime) |
| 5.6 | `H5_06_ham_chi_phi_social_mppi.png` | 5.2.4 | Script |
| 5.7 | `H5_07_chuoi_lenh_an_toan.png` | 5.2.5 | Script |
| 5.8 | `H5_08_luong_nhan_dien_phong.png` | 5.2.6 | Script |
| 5.9 | `H5_09_cay_tf.png` | 5.3.1 | Script |
| 5.10 | `H5_10_do_tre_jetson.png` | 5.3.3 | Script (số liệu `docs/E09_DEPTH_STGCNN.md`) |
| Ảnh chụp | RViz, ảnh debug YOLO, web OCR | 5.1.1, 5.2.2–5.2.6, 5.3.1 | Chụp thủ công theo lệnh trong từng mục |

**Tài liệu tham khảo gợi ý:** A. Mohamed, K. Qian, M. Elhoseiny, C. Claudel,
"Social-STGCNN: A Social Spatio-Temporal Graph Convolutional Neural Network for
Human Trajectory Prediction", CVPR 2020. G. Williams và cộng sự, "Information
Theoretic MPC for Model-Based Reinforcement Learning", ICRA 2017 (MPPI).
S. Macenski và cộng sự, "The Marathon 2: A Navigation System", IROS 2020 (Nav2).
