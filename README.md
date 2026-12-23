# Quét bản đồ và chạy Nav2 trên Jetson

[Hướng dẫn từ lúc clone đến khi robot tới phòng và gửi ảnh cho server OCR](HUONG_DAN_MAP_NAV2.md)

## Mạng khi chạy navigation trên Jetson

`navigation.launch.py` mặc định dùng Fast DDS qua bộ nhớ chung và UDP
`127.0.0.1`. Thiết lập áp dụng cho các tiến trình launcher mở, kể cả RViz
trên Jetson và agent micro-ROS dùng serial. ROS Jazzy tự đặt `SUBNET` khi
source. Launcher thay mặc định này và `LOCALHOST` bằng profile cục bộ có
64 cổng dò peer, giữ nguyên `ROS_DOMAIN_ID`. Các cấu hình riêng như XML,
static peers, discovery server, middleware khác và discovery OFF được giữ lại.

Sau khi source ROS và workspace, dùng cùng profile ở terminal phụ (CLI,
bridge hoặc RViz chạy riêng trên Jetson). Ví dụ với repo tại thư mục home

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/DynamuhSim-Hardware/ros2/dynamuhsim_navigation/config/fastdds_local.xml"
ros2 node list --no-daemon --spin-time 3
```

Nếu cần RViz hoặc node ROS trên máy khác, dùng terminal mới không đặt profile
cục bộ. Đặt `export DYNAMUHSIM_DDS_MODE=inherit` và
`export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` trước khi chạy launcher.
Đồng bộ thiết lập ở các tiến trình chạy riêng, kể cả file môi trường bridge.
Web qua HTTP không cần bật DDS qua LAN.

Khi backend Docker và bridge native cùng chạy trên Jetson, dùng IP của
`docker0` (kiểm tra bằng `ip -4 addr show docker0`) cho cả
`PBL6_BRIDGE_HOST` của bridge và phần host của `PBL6_JETSON_BRIDGE_URL`
trong backend. Giữ xác thực và cổng khớp nhau. Cách này chỉ dành cho
backend cùng máy. Nếu mở web qua SSH, chuyển tiếp cổng 8080 về
`127.0.0.1:8080` trên Jetson. Khi mất kết nối điều khiển, kiểm tra lại
trạng thái và cấp quyền mới theo quy trình vận hành. Không tự phát lại goal.

Khi mất mạng, so thời gian trong log ROS với các sự kiện sau

```bash
iw dev wlP1p1s0 link
ip -4 route
journalctl -b -u NetworkManager -u wpa_supplicant | grep -E 'DISCONNECTED|ssid-not-found|new lease'
journalctl -k -b | grep -Ei 'MalfTLP|AER:|rtl88x2ce|Unhandled context fault'
```

Nếu IP đổi sau khi kết nối lại thì cần kiểm tra điểm phát và DHCP. Khi có
`MalfTLP` kèm `rtl88x2ce ... can't recover`, lưu log kernel và kiểm tra
lại bằng Ethernet hoặc adapter Wi-Fi khác khi robot đã dừng. Tách DDS
không khôi phục được card PCIe bị lỗi. Không reset driver giữa phiên chạy.

Website/Jetson integration and the disabled-by-default single command owner are
documented in [Website ROS integration](docs/website_ros_integration.md).

Độ tin cậy mạng Website ↔ Jetson (hotspot 2.4 GHz): `start_web_nav.sh` và
`start_web_robot.sh` giữ DDS discovery trong Jetson (`ROS_AUTOMATIC_DISCOVERY_RANGE`
mặc định `LOCALHOST`; export `SUBNET` ở mọi terminal nếu cần RViz từ laptop).
Thứ tự chạy: `./start_web_nav.sh` → `bash ~/pbl6-web-bridge/jetson_bridge/start.sh`
→ `./run.sh` trên laptop. Chẩn đoán: `bash ~/pbl6-web-bridge/jetson_bridge/diag_jetson.sh <IP_LAPTOP>`.
Xem [docs/NETWORK_RELIABILITY_REPORT.md](docs/NETWORK_RELIABILITY_REPORT.md) và
[docs/NETWORK_TROUBLESHOOTING.md](docs/NETWORK_TROUBLESHOOTING.md).

## D435i RGB-D, YOLO26n và Social-STGCNN trên Jetson Orin Nano

Mặc định khi bật social, YOLO26n nhận diện người trên ảnh RGB. Depth đã căn
chỉnh cung cấp khoảng cách. Tracker nối các vị trí trong `odom` theo ID trước
khi Social-STGCNN dự báo 1,2 giây (Full52 mặc định) hoặc 4,8 giây
(`social_profile:=eth`, cần 2,8 giây lịch sử). `social_mode:=mppi` đưa lưới dự báo
vào MPPI. Có thể chọn `social_source:=depth` để chạy lại phân cụm hình học cũ.
Chỉ chạy một node YOLO. Nếu đã có node E09 riêng, thêm `social_start_yolo:=false`.

[V3 nhường đường sớm](docs/SOCIAL_V3.md) dùng Full52 với
`social_mode:=mppi social_profile:=full52 social_planning:=predictive`.
V3 là mặc định ở mọi launch điều hướng và demo `--navigate`, `social_planning:=grid` giữ cách chấm cũ. Chạy lại `bash setup_social.sh`
sau khi đổi nhánh vì bản tin lưới đã thay đổi.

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
