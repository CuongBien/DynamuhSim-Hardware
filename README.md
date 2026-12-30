# Quét bản đồ và chạy Nav2 trên Jetson

**[config.md](config.md): cấu hình bắt buộc, đọc trước khi sửa code hoặc giao việc cho AI.** ESP32 và Agent dùng 921600 baud, nên sau khi pull phải nạp lại ESP32.

[Hướng dẫn từ lúc clone đến khi robot tới phòng](HUONG_DAN_MAP_NAV2.md)

Website/Jetson integration and the disabled-by-default single command owner are
documented in [Website ROS integration](docs/website_ros_integration.md).

Độ tin cậy mạng Website ↔ Jetson (hotspot 2.4 GHz): `start_web_nav.sh` và
`start_web_robot.sh` giữ DDS discovery trong Jetson (`ROS_AUTOMATIC_DISCOVERY_RANGE`
mặc định `LOCALHOST`; export `SUBNET` ở mọi terminal nếu cần RViz từ laptop).
Thứ tự chạy: `./start_web_nav.sh` → `bash ~/pbl6-web-bridge/jetson_bridge/start.sh`
→ `./run.sh` trên laptop. Chẩn đoán: `bash ~/pbl6-web-bridge/jetson_bridge/diag_jetson.sh <IP_LAPTOP>`.
Xem [docs/NETWORK_RELIABILITY_REPORT.md](docs/NETWORK_RELIABILITY_REPORT.md) và
[docs/NETWORK_TROUBLESHOOTING.md](docs/NETWORK_TROUBLESHOOTING.md).

**Bắt đầu ở đây:** [Hướng dẫn chạy từ đầu](HUONG_DAN_TU_DAU.md), từ cài đặt, quét bản đồ tới điều khiển bằng website.

## D435i RGB-D, YOLO26n và Social-STGCNN trên Jetson Orin Nano

Mặc định khi bật social, YOLO26n nhận diện người trên ảnh RGB. Depth đã căn
chỉnh cung cấp khoảng cách. Tracker nối các vị trí trong `odom` theo ID trước
khi Social-STGCNN dự báo 4,8 giây (`social_profile:=dual`, mặc định, ghép Full52 với
checkpoint ETH của tác giả, chỉ cần 0,7 giây lịch sử). `social_mode:=mppi` đưa lưới dự báo
vào MPPI. Có thể chọn `social_source:=depth` để chạy lại phân cụm hình học cũ.
Chỉ chạy một node YOLO. Nếu đã có node E09 riêng, thêm `social_start_yolo:=false`.

[V4 tránh người theo xác suất](docs/SOCIAL_V4.md) dùng cả 5 kênh của mạng. Thêm
`social_profile:=full52` để chạy lại [V3](docs/SOCIAL_V3.md) khi đối chứng. `cv8`, `tutr`, `imm`, `full52_robust` và `tutr_robust` cũng dùng bộ né V3.
[Gần và xa](docs/GAN_XA.md): `social_profile:=near_far` dùng dự báo gần để phản ứng ngay, dự báo xa để lên kế hoạch,
và LiDAR để thấy người ngoài vùng camera.
[JMID](docs/JMID.md): `social_profile:=jmid`, thử nghiệm, dự báo chung 20 kịch bản cho cả nhóm.
[JMID xét rủi ro](docs/JMID_RISK.md): `social_profile:=jmid_risk`, thử nghiệm, cùng mạng JMID, thêm thoát mắc kẹt, nép chờ đám đông, khoá xung và chia nhân CPU.
[Người bị che khuất](docs/BAO_CAO_MAT_DAU.md): `social_memory:=2.5`, bật sẵn với ba bản trên. Báo cáo so robot không có AI, Near-Far và JMID.
[Đo trên tập công khai ETH](docs/DO_TREN_ETH.md): ADE, FDE, va chạm, gần người, SPL, và so với JMID gốc qua notebook Colab.
[Đo trên THÖR-MAGNI](docs/DO_TREN_THOR_MAGNI.md): cùng bộ chỉ số, trong phòng có bàn và tường.
[Chạy demo](docs/CHAY_DEMO.md): thư mục, lệnh và số đo của `jmid`, `near_far`, `jmid_risk`.
[Bảng so sánh các bản](docs/SO_DO_DUAL_NEAR_FAR.md#7-bản-nào-tốt-nhất-theo-số-liệu): không AI, `dual`, Near-Far, `jmid`, `jmid_risk` trên cả hai tập.
[Sơ đồ và công thức của JMID](docs/SO_DO_JMID.md): pipeline, mạng neural, trọng số, rủi ro và MPPI, có hình cho thuyết trình. Cùng kiểu cho [`dual` và Near-Far](docs/SO_DO_DUAL_NEAR_FAR.md).
V4 là mặc định ở mọi launch điều hướng và demo `--navigate`, `social_planning:=grid` giữ cách chấm cũ. Chạy lại `bash setup_social.sh`
sau khi đổi nhánh vì bản tin lưới đã thay đổi.

[Thu dữ liệu người đi bộ](docs/THU_DU_LIEU.md) ghi bag và vị trí chuẩn trên Jetson.
[Đánh giá ablation](docs/DANH_GIA_ABLATION.md) dùng dữ liệu đó để so Full52, TUTR, IMM và CV8 bằng một lệnh.

Demo độc lập **không cần Website/bridge**, tự mở RViz, mặc định map `corridor_ktx109`:

```bash
bash start_social_demo.sh                              # camera thật, motor tắt
bash start_social_demo.sh --navigate  # gửi goal trong RViz
bash start_social_demo.sh --navigate drive_mode:=diff_drive     # đổi kiểu truyền động
bash start_social_demo.sh --synthetic                  # không cần robot/camera
bash start_social_demo.sh --synthetic social_profile:=eth  # checkpoint ETH chính thức
```

Chạy `bash setup_social.sh` sau khi cập nhật mã. Dừng phiên robot/Website bridge
cũ trước khi demo camera thật. `--navigate` bật đầu ra motor và quyền Nav2 cục
bộ; chọn pose và goal trong RViz. Xem thêm `bash start_social_demo.sh --help`
và [quy trình demo độc lập](docs/E09_DEPTH_STGCNN.md#demo-độc-lập-không-cần-website).

Cả hai model mặc định chạy **TensorRT GPU** với CUDA Graph. Setup build engine
STGCNN trên Jetson. YOLO dùng engine có sẵn ở `~/.dynamuhsim/models/yolo26n_fp16.engine`.
Bật lớp **YOLO + depth** trong RViz khi cần xem khung và khoảng cách từng người.
GPU không sẵn sàng sẽ báo lỗi, không tự chuyển CPU. Xem [cấu hình GPU và đo tải](docs/E09_DEPTH_STGCNN.md#gpu-tensorrt-và-giảm-tải-cpu).

Xem [hướng dẫn cài đặt, kiểm tra và ghép MPPI](docs/E09_DEPTH_STGCNN.md).
Chạy `bash setup_social.sh` một lần sau khi lấy nhánh. Để đo khi robot đứng
yên, giữ truyền động tắt và chạy `bash start_web_nav.sh social_mode:=shadow`.
`start_web_nav.sh` mặc định bật `social_mode:=mppi social_source:=fused` và V3. Thêm
`social_mode:=off` để chạy navigation nền. Chỉ `mppi` thêm chi phí vào MPPI.

Terminal 1 chọn kiểu truyền động bằng tham số, rồi Ctrl+C và chạy lại để đổi:

```bash
bash start_web_nav.sh rviz:=true                        # mecanum + AI (mặc định)
bash start_web_nav.sh drive_mode:=diff_drive rviz:=true
```

RViz hiển thị lịch sử (xám), hiện tại (xanh), dự báo (cam), các mốc đến +1,2 s
và trạng thái AI. Đổi thành `social_mode:=shadow` để chỉ quan sát, hoặc `off`
để chạy navigation nền. Demo bằng quan sát tổng hợp và ONNX thật, không cần robot:

```bash
ros2 launch mecanum_social_grid social_demo.launch.py scenario:=crossing
```

Xem [cách build, source môi trường và kịch bản demo](docs/E09_DEPTH_STGCNN.md#demo-trực-quan-dự-báo).
