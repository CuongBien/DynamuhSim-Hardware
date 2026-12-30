# Hướng dẫn chạy DynamuhSim từ đầu

Đi từ máy chưa có mã tới robot tự chạy, tránh người bằng AI và điều khiển từ website.
Làm lần lượt mục 1 đến 3 một lần duy nhất. Những lần sau bắt đầu từ mục 4.

> **Chạy bản demo `jmid`, `near_far` hoặc `jmid_risk`:** xem [docs/CHAY_DEMO.md](docs/CHAY_DEMO.md). `cd` vào thư mục của bản đó và gõ
> `bash v4.sh`, không dùng `~/v4.sh` như các lệnh dưới đây, vì tệp ở `~` có thể chạy mã của thư mục khác.

| Máy | Việc |
|---|---|
| Jetson Orin Nano | ROS 2 Jazzy, LiDAR, camera, Nav2, AI, bridge cho web |
| ESP32-S3 | Bánh xe, encoder, IMU |
| Laptop | Website, mở bằng trình duyệt |

> **An toàn.** Các lệnh có ghi **BẬT MOTOR** làm robot chạy được. Lần đầu phải kê bánh khỏi mặt đất, có người
> giữ nút dừng khẩn cấp và để trống phía sau robot, vì khi kẹt nó tự lùi 0,30 m.
> AI tránh người bản V4 mới thử trong mô phỏng, chưa thử né người thật.

## 1. Cài trên Jetson, một lần

Jetson cần có sẵn JetPack (CUDA, TensorRT), ROS 2 Jazzy, driver RealSense và các workspace
`~/dynamuhsim_agent_ws` (micro-ROS Agent), `~/sllidar_ros2_ws` (LiDAR C1). Hướng dẫn này không cài các phần đó.

```bash
sudo apt update
sudo apt install python3-venv python3-opencv python3-colcon-common-extensions \
  libpcl-dev ros-jazzy-pcl-ros ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller \
  ros-jazzy-slam-toolbox ros-jazzy-interactive-markers ros-jazzy-teleop-twist-keyboard

cd ~
git clone -b feat/social-v4-uncertainty \
  https://github.com/CuongBien/DynamuhSim-Hardware.git DynamuhSim-Hardware-social-v4
cd ~/DynamuhSim-Hardware-social-v4
DYNAMUHSIM_WS=$HOME/dynamuhsim_social_v4_ws bash setup_social.sh
cp v4.sh ~/v4.sh
```

Đã có thư mục đó thì bỏ `git clone`. Chỉ đi tiếp khi thấy `Social-STGCNN self-test OK` và `Ready`.

Script cần model nhận diện người `~/.dynamuhsim/models/yolo26n_fp16.engine`. Nếu thiếu, tạo từ file ONNX của nhóm:

```bash
CONVERT_PYTHON=/path/venv/bin/python bash ros2/dynamuhsim_perception/scripts/build_yolo_trt_engine.sh ~/yolo26_demo/yolo26n.onnx
```

## 2. Nạp ESP32, chỉ khi firmware còn cũ

Mã này dùng **921600 baud**. Firmware baud khác sẽ mất IMU, encoder và lệnh lái. Ngắt nguồn motor trước.

```bash
cd ~/DynamuhSim-Hardware-social-v4
bash stop_robot.sh
~/.platformio/penv/bin/pio run -e esp32s3_microros -t upload --upload-port /dev/dynamuhsim_base
bash hardware_tests/jetson_check/run_hw_check.sh --only base
```

Lệnh cuối không được có `FAIL`. `INCOMPLETE` là bình thường. Chi tiết ở [HUONG_DAN_FIRMWARE.md](HUONG_DAN_FIRMWARE.md).

## 3. Cài website trên laptop, một lần

Cần Git và Docker có Compose v2.

```bash
cd ~
git clone -b feat/refactor-website https://github.com/nguyenhieu126/DynamuhSim-Website.git
cd DynamuhSim-Website
cp .env.example .env
nano .env
```

Sửa các dòng có sẵn, không thêm dòng trùng:

```dotenv
VITE_DATA_MODE=live
PBL6_DATA_MODE=live
ROBOT_PROVIDER=jetson_ros
PBL6_JETSON_BRIDGE_URL=http://IP_JETSON:8765
PBL6_JETSON_BRIDGE_TOKEN=token_cua_bridge
PBL6_ENABLE_LIVE_CONTROL=true
PBL6_ENABLE_NAVIGATION=true
PBL6_SECURE_COOKIES=false
PBL6_AUTH_COOKIE_SECURE=false
```

- `IP_JETSON`: chạy `hostname -I` trên Jetson, lấy địa chỉ Wi-Fi đầu tiên. Laptop phải cùng mạng.
- Token: là giá trị `PBL6_BRIDGE_TOKEN` trong `~/DynamuhSim-Website/pbl6-web-bridge/jetson_bridge/.env` trên Jetson.
  Không đưa token lên GitHub hay gửi vào nhóm chat.
- Điền `PBL6_DATABASE_URL` và `PBL6_DATABASE_URL_DIRECT` của nhóm. Thiếu thì không đăng nhập được.

Cài bridge trên Jetson và tạo database mới: xem [HUONG_DAN_WEB_LAPTOP.md](HUONG_DAN_WEB_LAPTOP.md), mục 2 và 4.

## 4. Trước mỗi lần chạy

Từ mục này, mọi lệnh `v4.sh` chạy trên **Jetson**. T1, T2, T3 là các terminal riêng, để mở suốt phiên.

```bash
ssh wina_robot@IP_JETSON
bash ~/v4.sh check    # phải có ESP32, LiDAR, camera, model và đủ 4 package
bash ~/v4.sh stop     # chỉ khi còn phiên cũ, tắt cả bridge
```

Mỗi lúc chỉ chạy **một** trong các lệnh `map`, `demo`, `nav`, `web`. Quên lệnh thì gõ `bash ~/v4.sh help`.

## 5. Chưa có bản đồ: quét mới

`phong_moi` là tên tự đặt, không dấu, không khoảng trắng. RViz mở trên màn hình Jetson.

| Terminal | Lệnh | Việc |
|---|---|---|
| T1 | `bash ~/v4.sh map phong_moi` | Bật SLAM và RViz, **BẬT MOTOR** |
| T2 | `bash ~/v4.sh drive` | Lái: `i` tiến, `,` lùi, `j` `l` xoay, `k` dừng |
| T3 | `bash ~/v4.sh mark` | Tới cửa phòng, dừng, gõ `E2.104` rồi Enter. Xong gõ `q` |
| T3 | `bash ~/v4.sh save phong_moi` | Lưu khi T1 **vẫn đang chạy** |

1. Đi chậm, quét hết lối rẽ rồi quay lại gần điểm xuất phát. Tránh cầu thang và mép sàn, vì chế độ này không
   kiểm tra mặt sàn bằng camera.
2. Chờ `Map saved successfully` rồi mới Ctrl+C ở T2 và T1. Bản đồ nằm ở `~/maps`.
3. Cần chỉnh vị trí phòng thì chạy `bash ~/v4.sh edit phong_moi`, chọn **Interact** và kéo đĩa xanh.

## 6. Có bản đồ: chạy bằng RViz

```bash
bash ~/v4.sh maps              # danh sách bản đồ
bash ~/v4.sh demo e2_tang1_01  # T1: motor tắt, xem AI trước
```

Khi cảm biến và bản đồ đúng, Ctrl+C rồi chạy thật:

```bash
bash ~/v4.sh nav e2_tang1_01   # T1: BẬT MOTOR
```

1. Trong RViz bấm **2D Pose Estimate**, kéo mũi tên đúng vị trí và hướng thật. Laser phải khớp tường.
2. Gửi đích bằng **Nav2 Goal** trong RViz, hoặc ở T2 chạy `bash ~/v4.sh room E2.104` nếu bản đồ có phòng.
   Ctrl+C ở T2 để hủy.

## 7. Chạy bằng website trên laptop

1. **Jetson T1:** `bash ~/v4.sh web e2_tang1_01`
2. **Jetson T2:** `bash ~/v4.sh bridge readonly`, chỉ xem, chưa điều khiển.
3. **Laptop:** `cd ~/DynamuhSim-Website`, rồi `bash run.sh --build` cho lần đầu. Lần sau dùng `--quick`. Đổi IP hoặc
   token thì dùng `--recreate`.
4. **Laptop:** mở http://localhost:8080, đăng nhập, kiểm tra LIVE và cảm biến đang cập nhật.
5. **Jetson T2:** Ctrl+C, rồi `bash ~/v4.sh bridge control` để **cho phép điều khiển**. Dùng `manual` nếu chỉ lái tay.
6. **Lái tay:** vào **Điều khiển tay**, giữ **Giới hạn tốc độ** ở 25 %, bấm **Nhận quyền lái**, dùng W A S D Q E. Phím cách để dừng.
7. **Tự chạy:** bấm **Trả quyền lái**, vào **Bản đồ & Điều hướng → Đặt vị trí bắt đầu → Đặt mục tiêu → Đi tới**.

Chế độ web dùng ảnh độ sâu để thấy vật thấp và mép sàn phía trước, từ 0,42 m trở ra, nhưng không bật bộ giám sát mặt sàn chặt như `nav`.
Vẫn tránh cầu thang và mép sàn.

## 8. Xem AI tránh người

```bash
bash ~/v4.sh ai
```

Hai tần số phải đều, `/perception/human_detections` gần 15 Hz. `action` chỉ có khi robot đang chạy tới đích.

| action | Nghĩa |
|---|---|
| `KEEP` | Không có xung đột, đi tiếp |
| `LEFT`, `RIGHT` | Né sang trái hoặc phải |
| `YIELD`, `STOP` | Đi chậm nhường đường hoặc dừng |
| `BASE` | **AI mất dự báo, dừng xe và kiểm tra camera** |

- Chứng minh dự đoán mà không cần motor: chạy `demo`, đứng cách robot 2 m rồi bước sang một bên. RViz hiện elip và
  nhãn `person will be on robot's LEFT/RIGHT (xx%)`.
- `ai` in dòng `ĐANG CHẠY` cho biết chế độ thật, dù khởi động từ web hay terminal. Hai bên dùng chung chế độ trong
  `social_env.sh`. Muốn xem RViz qua RustDesk khi chạy bằng web thì thêm `rviz:=true`.
- So với bản cũ: thêm `social_profile:=full52` vào cuối lệnh `demo`, `nav` hoặc `web`.
- Cách hoạt động, số liệu và giới hạn: [docs/SOCIAL_V4.md](docs/SOCIAL_V4.md).

## 9. Dừng

Hủy đích → đợi robot đứng yên → Ctrl+C T2 → Ctrl+C T1. Laptop chạy `bash run.sh --stop`.
Robot chạy sai thì bấm dừng khẩn cấp ngay, không đợi phần mềm.

## 10. Lỗi hay gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `đang có phiên robot khác` | `bash ~/v4.sh stop` rồi chạy lại |
| `chưa build` | Chạy lại `setup_social.sh` ở mục 1 |
| Thiếu `/dev/dynamuhsim_base` hoặc `/dev/rplidar` | Rút cắm lại USB, xem nguồn ESP32 và LiDAR |
| Mất cả IMU, encoder và lệnh lái | Firmware sai baud, làm lại mục 2 |
| Laser lệch tường | Đặt lại **2D Pose Estimate** (RViz) hoặc **Đặt vị trí bắt đầu** (web) |
| Robot đứng yên | Kiểm tra đã đặt vị trí ban đầu chưa, chỉ một nguồn lệnh: `ros2 topic info /dynamuhsim/cmd_vel` |
| Web báo OFFLINE | So `PBL6_JETSON_BRIDGE_URL` với địa chỉ T2 in ra, sửa `.env` rồi `bash run.sh --recreate` |
| Web không đăng nhập được | Kiểm tra Internet và hai dòng `PBL6_DATABASE_URL` |
