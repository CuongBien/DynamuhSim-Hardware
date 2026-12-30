# Điều khiển robot từ laptop qua web

> **Bản demo `jmid`, `near_far`, `jmid_risk`:** lệnh T1, T2, nhánh cho laptop và cách đổi IP hoặc Wi-Fi nằm ở [docs/CHAY_DEMO.md](docs/CHAY_DEMO.md).
> Các lệnh `~/run_web_*.sh` dưới đây chạy mã trong `~/DynamuhSim-Hardware`, không phải bản demo.

Trên laptop Ubuntu, mở **3 terminal**. T1 và T2 SSH vào Jetson. T3 chạy Docker ngay trên laptop. Giữ T1 và T2 mở suốt phiên. Dùng Wi-Fi riêng, tin cậy, cho phép các máy kết nối với nhau.

| Terminal | Chạy ở đâu | Chức năng |
|---|---|---|
| T1 | Jetson | ROS 2 Jazzy, micro-ROS Agent, LiDAR, camera, Nav2 và AI |
| T2 | Jetson | Bridge HTTP cổng 8765 |
| T3 | Laptop | FastAPI và React/Nginx tại http://localhost:8080 |

Các lệnh dùng Jetson `wina_robot` đã cài JetPack, ROS Jazzy và driver. IP Wi-Fi lúc kiểm tra là `10.66.246.12`. Nếu đổi mạng, xem `ip -br -4 addr show wlP1p1s0` trên Jetson và thay IP trong SSH và file cấu hình laptop.

## 1. T1 · Kiểm tra và build Jetson

```bash
ssh wina_robot@10.66.246.12
cd ~/DynamuhSim-Hardware
ls -l /dev/dynamuhsim_base /dev/rplidar
lsusb | grep -i RealSense
ls -lh ~/.dynamuhsim/models/yolo26n_fp16.engine
```

Máy hiện tại nhận ESP32-S3 qua `ttyACM0`, LiDAR qua `ttyUSB0` và camera D435i. Nếu ESP32 đã có firmware micro-ROS thì bỏ qua bước nạp. **Chỉ khi cần cập nhật firmware**, ngắt nguồn động cơ, dừng Agent, xác nhận cổng rồi chạy trong thư mục Hardware.

```bash
~/.platformio/penv/bin/pio run -e esp32s3_microros -j 1
~/.platformio/penv/bin/pio run -e esp32s3_microros -t upload --upload-port /dev/dynamuhsim_base -j 1
```

Build ROS và AI lần đầu hoặc sau khi cập nhật Hardware. Chỉ tiếp tục khi thấy `Social-STGCNN self-test OK` và `Ready`.

```bash
cd ~/DynamuhSim-Hardware
export DYNAMUHSIM_WS="$HOME/dynamuhsim_rooms_ws"
bash setup_social.sh
```

Giữ đúng biến `DYNAMUHSIM_WS` vì script build mặc định dùng workspace khác với `~/run_web_bridge.sh`.

## 2. T2 · Kiểm tra bridge

```bash
ssh wina_robot@10.66.246.12
cd ~/DynamuhSim-Website/pbl6-web-bridge
source /opt/ros/jazzy/setup.bash
source ~/dynamuhsim_rooms_ws/install/local_setup.bash
.venv/bin/python -c 'import jetson_bridge.service, cv2, paho.mqtt.client; from dynamuhsim_control.ros_node import CommandOwner; print("Bridge OK")'
```

Nếu thiếu môi trường Python hoặc thư viện, chạy tại đây rồi kiểm tra lại.

```bash
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r jetson_bridge/requirements.txt
```

File riêng của bridge là `~/DynamuhSim-Website/pbl6-web-bridge/jetson_bridge/.env`. Máy đã có token và tự chọn IP theo Wi-Fi đã cho phép. Giữ nguyên file này. Bản ở `~/pbl6-web-bridge` dùng cấu hình khác.

## 3. T3 · Cấu hình laptop

Chạy trực tiếp trên laptop. Cần Git, Bash, Python 3, curl, Docker Engine và Compose v2. Cần Internet để build lần đầu và truy cập Neon nếu dùng database của nhóm.

```bash
docker compose version
docker info >/dev/null
cd ~
test -d DynamuhSim-Website || git clone -b feat/refactor-website https://github.com/nguyenhieu126/DynamuhSim-Website.git
cd ~/DynamuhSim-Website
git branch --show-current
test -f .env || cp .env.example .env
chmod 600 .env
nano .env
```

Dùng nhánh `feat/refactor-website` cùng phiên bản với bridge. Sửa các dòng có sẵn, tránh thêm khóa trùng. Với HTTP trên localhost, dùng các giá trị sau.

```dotenv
VITE_DATA_MODE=live
PBL6_DATA_MODE=live
ROBOT_PROVIDER=jetson_ros
PBL6_JETSON_BRIDGE_URL=http://10.66.246.12:8765
PBL6_ENABLE_LIVE_CONTROL=true
PBL6_ENABLE_NAVIGATION=true
PBL6_SECURE_COOKIES=false
PBL6_AUTH_COOKIE_SECURE=false
```

- Điền `PBL6_JETSON_BRIDGE_TOKEN` bằng giá trị `PBL6_BRIDGE_TOKEN` trong file riêng ở T2. Chỉ lưu trong `.env` của backend, không nhập token vào trình duyệt.
- Giữ cấu hình đăng nhập của nhóm. Nếu tạo file mới, điền `PBL6_DATABASE_URL` (Neon pooled) và `PBL6_DATABASE_URL_DIRECT` (direct) của cùng database. Lưu trong nano bằng **Ctrl+O → Enter → Ctrl+X**.
- Nếu chỉ lái tay, đặt `PBL6_ENABLE_NAVIGATION=false` và dùng `--manual` ở bước 5.

## 4. Khởi động theo thứ tự T1 → T2 → T3

**Nhánh `feat/near-far-forecast`** dùng `v4.sh` trong chính thư mục của nhánh cho cả T1 và T2. Các file `~/run_web_*.sh`
bên dưới luôn chạy mã trong `~/DynamuhSim-Hardware`.

```bash
cd ~/DynamuhSim-Hardware-nearfar
DYNAMUHSIM_WS=~/dynamuhsim_near_far_ws bash setup_social.sh                       # một lần
bash v4.sh web corridor_ktx109 social_profile:=near_far rviz:=true   # T1, RViz hiện trên màn hình Jetson (RustDesk)
bash v4.sh bridge readonly                                           # T2, đổi thành control khi đã kiểm tra
bash v4.sh ai                                                        # terminal khác: xem chế độ đang chạy
```

**T1** chạy cấu hình sẵn cho hành lang KTX109, vùng cấm tương ứng, Nav2 Mecanum (đi ngang được, mặc định; thêm `drive_mode:=diff_drive` vào cuối lệnh nếu muốn khóa trục ngang) và dự báo người bằng LiDAR + RGB-D, TensorRT và MPPI.

```bash
bash ~/run_web_fused.sh
```

Chỉ dùng Auto khi bản đồ khớp vị trí thật. Ví dụ nếu đang ở E2 tầng 1, dùng lệnh dưới đây **thay cho** lệnh trên. Đổi map phải dừng phiên cũ trước. Script tự tìm file `_keepout.yaml` cùng tên.

```bash
bash ~/DynamuhSim-Hardware/start_web_nav.sh ~/maps/e2_tang1_01.yaml \
  drive_mode:=mecanum social_mode:=mppi social_source:=fused social_backend:=tensorrt
```

**T2** kiểm tra cảm biến trước khi mở quyền điều khiển. Không chạy thêm Agent, teleop hoặc bridge khác.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout 10 ros2 topic echo /dynamuhsim/diagnostics --once --qos-reliability best_effort
ros2 topic info /dynamuhsim/cmd_vel
bash ~/run_web_bridge.sh --readonly
```

Kiểm tra Agent kết nối, IMU khởi tạo thành công, encoder `ready` và chưa có publisher điều khiển motor trước khi bật bridge điều khiển. T2 in ra `PBL6_JETSON_BRIDGE_URL`. Đối chiếu với T3.

**T3** build và kiểm tra web.

```bash
cd ~/DynamuhSim-Website
bash run.sh --build
curl -fsS http://localhost:8080/api/health | python3 -m json.tool
curl -sS http://localhost:8080/api/health/database
```

Kết quả cần có `mode=live`, `ros_connected=true`, `hardware_connected=true`, database `ok`. Khi chỉ xem, `physical_control_enabled=false` là đúng.

**Chỉ cho database mới, trống, do bạn quản lý**. Sau khi xác nhận đúng URL direct, tạo bảng và tài khoản Admin đầu tiên. Bỏ qua nếu dùng database nhóm đã có tài khoản.

```bash
docker compose exec backend python -m alembic upgrade head
read -rp "Email Admin: " ADMIN_EMAIL
docker compose exec backend python -m app.db.cli bootstrap-admin --email "$ADMIN_EMAIL" --name "PBL6 Admin"
```

## 5. Bật điều khiển và lái thử

1. **Laptop** mở [Dashboard](http://localhost:8080), đăng nhập **ADMIN** hoặc **OPERATOR**. Kiểm tra trạng thái LIVE, IMU, encoder, LiDAR và camera cập nhật.
2. **Tại robot** kê chắc bánh khỏi mặt đất khi thử lần đầu. Có người trực nút ngắt nguồn motor. Chỉ bật điều khiển khi đã kiểm tra phần cứng và chấp nhận điều kiện an toàn (`PBL6_SAFETY_ACCEPTED=true` ở T2).
3. **T2** nhấn **Ctrl+C** để dừng bản chỉ xem, sau đó chạy một trong hai chế độ.

```bash
bash ~/run_web_bridge.sh --control
```

Dùng `bash ~/run_web_bridge.sh --manual` nếu chỉ lái tay. T3 kiểm tra lại `/api/health` như bước 4, chờ `physical_control_enabled=true` và trạng thái cảm biến ổn định.

4. **Laptop** mở [Điều khiển tay](http://localhost:8080/manual-control), giữ **Giới hạn tốc độ** ở **25%** → **Nhận quyền lái**. Chờ dòng **Bạn đang có quyền lái**.
5. Giữ từng phím ngắn rồi thả. **W/S** tiến/lùi, **A/D** trượt trái/phải, **Q/E** quay trái/phải. Xác nhận bánh thực sự dừng khi thả phím và khi bấm **STOP**. Nếu bánh không dừng, ngắt nguồn motor ngay. Bấm **Trả quyền lái** khi xong.

## 6. Đi tới điểm trên bản đồ

Chỉ thử trên mặt sàn trống, đúng bản đồ, sau khi đã kiểm tra dừng và nhả quyền Manual. Cần bridge `--control` và laptop bật `PBL6_ENABLE_NAVIGATION=true`.

1. Mở [Bản đồ & Điều hướng](http://localhost:8080/mapping-navigation).
2. Bấm **Đặt vị trí bắt đầu** rồi nhấn và kéo tại vị trí thật theo hướng đầu robot. Thao tác này gửi vị trí ngay. Chờ **Đã định vị trên bản đồ** ghi **Có** và kiểm tra vị trí, hướng robot trên bản đồ.
3. Bấm **Đặt mục tiêu** → chọn điểm gần, trống → kiểm tra hướng → **Đi tới**. Robot chạy ngay.
4. Dùng **Hủy hành trình** để hủy. Nếu robot đi sai hướng, dùng **STOP** và kiểm tra robot thực tế.

### Kiểm tra AI trước và trong khi chạy

AI bật mặc định. Mất camera hoặc LiDAR quá 0,5 s thì robot dừng, có lại thì đi tiếp. Nhưng nếu chỉ node AI dừng, Nav2 có thể vẫn chạy và chỉ né vật cản thường. Vì vậy phải kiểm tra trước mỗi lần gửi goal, trong terminal SSH thứ hai trên Jetson.

```bash
source ~/dynamuhsim_rooms_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout 8 ros2 topic hz /perception/human_detections
timeout 8 ros2 topic hz /social/grid
ros2 topic echo /social/decision --field action
```

Hai lệnh đầu phải báo tần số đều, `/perception/human_detections` gần 15 Hz. Lệnh cuối chỉ có dữ liệu khi đang chạy goal. `KEEP`, `YIELD`, `STOP`, `LEFT`, `RIGHT`, `GRID` nghĩa là AI đang hoạt động, `BASE` nghĩa là mất dự báo và phải dừng xe. Khi không tiến được khoảng 8 giây, xe tự lùi 0,30 m, nên phải để trống phía sau xe.

## 7. Dừng và chạy lại

- Dừng theo thứ tự **Hủy hành trình** nếu có → **STOP** → xác nhận bánh dừng → nhả quyền → **Ctrl+C** ở T2 rồi T1 → T3 chạy `bash run.sh --stop`.
- Lần sau giữ nguyên cấu hình, bắt đầu từ bước 4. T3 dùng `bash run.sh --quick` khi image đã có, `bash run.sh --recreate` khi chỉ đổi IP hoặc token, `bash run.sh --build` khi đổi mã web hoặc biến `VITE_*`.

| Hiện tượng | Kiểm tra |
|---|---|
| Web OFFLINE | T3 chạy `curl -sS -o /dev/null -w '%{http_code}\n' --max-time 3 http://10.66.246.12:8765/health`. Mã 401 là đã tới bridge khi chưa gửi token. Nếu timeout, kiểm tra IP T2, mạng và cổng 8765. Nếu tới được, đối chiếu token rồi recreate. |
| Không đăng nhập được | Kiểm tra `/api/health/database`, Internet, tài khoản ACTIVE và đúng địa chỉ `http://localhost:8080`. |
| Robot not ready | Kiểm tra mode bridge, quyền tài khoản, IMU, encoder và LiDAR. Khi đã bật điều khiển, `ros2 topic info /dynamuhsim/cmd_vel -v` trên Jetson chỉ được có một publisher của bridge. |
| Không gửi được goal | Kiểm tra đã nhả Manual, dùng đúng map, AMCL đã định vị và Nav2 đã active qua `ros2 lifecycle get /bt_navigator` trên Jetson. |
