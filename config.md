# Cấu hình bắt buộc của DynamuhSim

Cập nhật 24/12/2026, nhánh `feat/refactor-hardware`.

Đọc file này trước khi sửa code hoặc giao việc cho AI. Các giá trị dưới đây đã được chỉnh nhiều lần trên nhánh hiện tại. Khi dùng AI, thêm câu này vào prompt:

> Đọc `config.md` trước. Giữ nguyên mọi giá trị trong đó, trừ khi tôi yêu cầu đổi đích danh. Nếu đổi, cập nhật `config.md` trong cùng commit.

Nếu file này khác với code thì code đúng. Hãy sửa lại file này.

## 1. ESP32-S3 và Jetson: 921600 baud

**Mọi firmware ESP32 và mọi công cụ đọc cổng ESP32 đều dùng 921600.** Lệch baud thì mất cùng lúc IMU, encoder, diagnostics và lệnh `cmd_vel`.

| Nơi khai báo | Giá trị |
|---|---|
| `include/config/settings.h` | `SERIAL_BAUD = 921600`, nguồn chung cho mọi firmware |
| `include/microros/config.h` | `BAUD = Config::SERIAL_BAUD` |
| `platformio.ini` | `monitor_speed = 921600` |
| `ros2/dynamuhsim_bringup/launch/robot.launch.py`, `wheel_odom.launch.py` | `agent_baud` mặc định `921600` |
| `microros/calibrate_encoders.py` | `--baud` mặc định `921600` |
| `hardware_tests/jetson_check/hw_check.py` | `ESP_BAUD = 921600` |

`python3 microros/tests/run_tests.py` báo lỗi nếu các nơi trên lệch nhau.

**Không đổi các số baud sau, chúng không thuộc đường ESP32:**

- `ros2/dynamuhsim_lidar/config/x3.yaml`: `115200`, cố định theo YDLIDAR X3.
- `ros2/dynamuhsim_lidar/config/c1.yaml`: `460800`, cố định theo RPLIDAR C1. Đây là cổng khác với ESP32.
- `ROM_BAUD = 115200` trong `hw_check.py`: ROM của ESP32-S3 luôn in log khởi động ở tốc độ này.

Lý do chọn 921600: mỗi mẫu IMU chiếm khoảng 340 byte. Tải ước tính của cả IMU, encoder 20 Hz và diagnostics 1 Hz:

| IMU | 115200 | 460800 | 921600 |
|---|---|---|---|
| 20 Hz | khoảng 110% | khoảng 28% | khoảng 14% |
| **100 Hz** | quá tải | khoảng 87%, dễ trễ và hụt ping | **khoảng 44%** |

### Sau khi pull về Jetson

Launch và firmware phải đổi cùng nhau. **Chỉ pull mà chưa nạp ESP32 thì robot sẽ mất kết nối**, vì Agent đã chạy 921600 còn ESP32 vẫn chạy 115200 hoặc 460800.

1. Ngắt nguồn công suất motor, rồi dừng phiên cũ (lệnh này dừng cả web bridge).

   ```bash
   bash stop_robot.sh
   ```

2. Lấy code.

   ```bash
   git checkout feat/refactor-hardware && git pull
   ```

3. Nạp ESP32.

   ```bash
   ~/.platformio/penv/bin/pio run -e esp32s3_microros -t upload --upload-port /dev/dynamuhsim_base
   ```

4. Nếu workspace build bằng `--symlink-install` (mặc định của `setup_social.sh`) thì launch mới có hiệu lực ngay. Nếu không, build lại `dynamuhsim_bringup`.
5. Kiểm tra khi motor vẫn tắt nguồn.

   ```bash
   bash hardware_tests/jetson_check/run_hw_check.sh --only base
   ```

Khi robot đang chạy, xem trực tiếp:

```bash
ros2 topic echo /dynamuhsim/diagnostics --qos-reliability best_effort --once | grep -A1 -E 'link_stats|imu_i2c_errors|time_sync'
```

| Kết quả | Ý nghĩa |
|---|---|
| `link_stats` có `baud=921600` | Đúng firmware mới |
| `baud` khác, hoặc không có `link_stats` | Firmware cũ, Agent đang được chạy ở baud cũ |
| Không có diagnostics | Thường là lệch baud. `hw_check` báo `OLD_BAUD` nếu ESP32 còn bản 115200 hoặc 460800 |

Tạm chạy firmware cũ khi chưa nạp được: thêm `agent_baud:=460800` (hoặc `115200`, đúng bản đang nạp) vào `robot.launch.py` hoặc `wheel_odom.launch.py`.

## 2. Hai lỗi đã sửa, không được làm hỏng lại

### Rớt lệnh ghi I2C của IMU

Thư viện SparkFun ICM-20948 bỏ qua kết quả ghi và luôn báo thành công. Driver cũ đổi bank thanh ghi ở mỗi mẫu. Chỉ một lệnh đổi bank bị rớt là driver đọc sai bank, và IMU mất khoảng 5,3 giây (đo bằng mô phỏng với thư viện thật).

Bắt buộc giữ trong `src/drivers/imu_driver.cpp`:

- Dùng `CheckedIcm20948::beginChecked()`, không gọi `imu.begin()` của thư viện.
- Đọc mẫu bằng `readSample()`, chỉ trong bank 0. Không dùng `getAGMT()` cho từng mẫu.
- Lệnh ghi bị từ chối được thử tối đa 3 lần. Timeout thì không thử lại.
- Sau mọi lỗi đọc hoặc ghi, driver chọn lại bank ở lần đọc kế tiếp.

`imu_i2c_errors` trong diagnostics đếm từ lúc ESP32 khởi động:

| Trường | Ý nghĩa |
|---|---|
| `write` | Số lần ghi bị từ chối, kể cả lần thử lại thành công |
| `lost` | Số lệnh ghi hỏng sau khi đã thử lại |
| `read` | Số lần đọc không đủ dữ liệu |
| `recover` | Số lần mở lại bus và dò lại IMU |
| `wire` | Mã lỗi ghi gần nhất: 2 là NACK, 5 là timeout |

Các số tăng đều nghĩa là lỗi ở dây, điện trở kéo lên, nguồn hoặc chip IMU. Phần mềm giờ chịu được lỗi lẻ, không sửa được phần cứng.

### Hụt đồng bộ giờ

Mỗi 5 giây ESP32 hỏi giờ Agent một lần. Firmware cũ hụt một lần là ngừng gửi cả IMU và encoder tới lần hỏi sau (khoảng 5 giây). CommandOwner cũng chặn di chuyển vì `time_sync` khác `synced`.

Bắt buộc giữ trong `include/microros/telemetry.h` và `microros/src/main.cpp`:

- Khi hụt, tiếp tục dùng độ lệch giờ gần nhất tối đa 30 giây (`ClockSync::HOLD_NS`), và hỏi lại sau khoảng 100 ms.
- Không dùng `rmw_uros_epoch_synchronized()` để quyết định có gửi dữ liệu hay không. Thư viện xóa cờ này mỗi khi hụt.
- Phiên Agent mới phải đồng bộ lại từ đầu, không dùng giờ của phiên cũ.

Trong `link_stats`, `sync_errors` đếm số lần hụt và `sync_age_ms` là tuổi của lần đồng bộ gần nhất. `sync_age_ms` vượt 5000 nghĩa là đang chạy bằng giờ giữ lại.

## 3. Firmware ESP32

File: `include/microros/config.h`, `include/config/settings.h`, `include/config/pins.h`.

| Nhóm | Giá trị |
|---|---|
| Motor PWM/IN1/IN2 | FL 14/8/9, FR 12/4/5, RL 15/10/11, RR 13/6/7 |
| Đảo chiều motor | FL và RL đảo, FR và RR không |
| Encoder A/B | FL 1/2, FR 35/36, RL 18/21, RR 37/38 |
| Dấu encoder | FL -1, FR 1, RL -1, RR 1 |
| Xung mỗi vòng bánh | 900.8 (x4, đã đo) |
| Hình học bánh | bán kính 0.031 m, nửa dài 0.055 m, nửa rộng 0.090 m |
| Tốc độ bánh tối đa | 29.3 rad/s |
| PID vận tốc | `kp 10`, `ki 45`, `kff 7`, `coulombFfPwm 80`, `velAlpha 0.45`, chu kỳ 20 ms |
| PWM | 1000 Hz, 8 bit, tối đa 255 |
| Tự dừng khi mất lệnh | 300 ms (`COMMAND_MS`) |
| IMU | đọc và gửi 100 Hz (`IMU_SAMPLE_MS = 10`) |
| Chu kỳ gửi khác | encoder 20 Hz, diagnostics 1 Hz |
| I2C | SDA 16, SCL 17, 100 kHz, timeout 20 ms |
| Thang đo ICM-20948 | ±2 g, ±250 °/s, lọc DLPF 23.9 Hz cho cả accel và gyro |

- `coulombFfPwm` tăng từ 55 lên 80 để bánh thắng ma sát sàn. Giảm xuống thì robot dễ đứng ì ở tốc độ thấp.
- Bộ lọc IMU phải dưới 50 Hz (nửa tần số lấy mẫu). Gyro tăng từ 11.6 lên 23.9 Hz để theo kịp lúc xoay gấp.
- Đọc một mẫu IMU mất khoảng 2,7 ms trên bus 100 kHz, tức khoảng 27% thời gian. Không cần tăng I2C lên 400 kHz.
- IMU gửi khi có mẫu mới, không dùng bộ hẹn giờ riêng. Hai bộ hẹn giờ 10 ms sẽ lệch pha và mất mẫu.
- Thứ tự bánh luôn là FL, FR, RL, RR.
- Micro-ROS chỉ có 3 publisher và 1 subscriber (`microros/colcon.meta`). Thêm topic thì phải tăng giới hạn này và build lại thư viện.
- Diagnostics có 21 trường, ước tính tối đa khoảng 1,5 KB trong giới hạn 2048 byte mỗi gói. Thêm trường dài thì phải tính lại.

## 4. Mặc định bắt buộc khi lái robot

| Mục | Mặc định |
|---|---|
| Truyền động | `drive_mode:=mecanum`. Chạy đầu hướng theo đường, chỉ đi ngang hoặc lùi khi cần. `diff_drive` chỉ dùng khi truyền `drive_mode:=diff_drive` |
| AI tránh người | Bật ở `navigation`, `rviz_navigation`, `first_navigation`: `social_mode:=mppi`, `social_profile:=dual`, `social_planning:=predictive`, `social_source:=fused` (riêng `start_social_demo.sh` dùng `yolo_rgbd`), `social_weight:=8.0` |
| Thoát kẹt | `config/navigate_with_backoff.xml`: sau 8 giây không tiến triển thì lùi 0,30 m, rồi xóa costmap, chờ 2 giây. Không xoay. Tối đa 20 lần cho cả chuyến. Đích không có đường tới thì báo hỏng sau khoảng 10 giây. Lỗi tạm thời (mất tọa độ một nhịp, máy trả lời chậm, có người đứng ở đích) thì thử lại, không báo hỏng |

- Launch lái robot mới, kể cả launch thử nghiệm, phải có đủ thoát kẹt và AI tránh người. Dùng lại `dynamuhsim_control/social_launch.py` và `motion_config.py`.
- Giới hạn lùi `min_velocity[0]` của `velocity_smoother` phải âm. Đặt bằng 0 thì bước lùi thoát kẹt bị chặn.
- Giới hạn ngang phải khớp giữa MPPI `vy_max` và `velocity_smoother`. Smoother bằng 0 thì robot không bao giờ đi ngang.
- `default_server_timeout` của `bt_navigator` là 2000 ms. Để 200 ms thì Jetson bận trả lời trễ một lần là cả chuyến bị báo "không tới được mục tiêu".
- `corridor_ahead` (6,0 m, chỉ `jmid` và `jmid_risk`) bật phần né người trong hành lang, xem [JMID](docs/JMID.md#gặp-người-trong-hành-lang). Đặt 0 để tắt.
- `predictive` chỉ chạy với `mppi`. `dual` là V4 (hai checkpoint, dùng độ bất định), `full52` là V3 để đối chứng. `cv8`, `tutr`, `imm` cũng dùng bộ né V3. `eth` phải dùng `social_planning:=grid`. Xem [SOCIAL_V4](docs/SOCIAL_V4.md).
- `social_memory` (2,5 s, bật sẵn với `near_far`, `jmid`, `jmid_risk`) giữ người đang đi mà bị khuất trong dự báo. Không nâng `MAX_GAP_NS` thay cho nó, xem [BAO_CAO_MAT_DAU](docs/BAO_CAO_MAT_DAU.md).

## 5. Nav2 và MPPI

File chính: `ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml`.

| Tham số | Giá trị |
|---|---|
| Tốc độ controller | 20 Hz, `model_dt 0.05`, `time_steps 35`, `batch_size 400`, `iteration_count 3` |
| MPPI | `motion_model Omni`, `open_loop true`, `temperature 0.14`, `gamma 0.015`, `regenerate_noises false` |
| Vận tốc | `vx_max 0.30`, `vx_min -0.12`, `vy_max 0.18`, `wz_max 1.00` |
| Nhiễu lấy mẫu | `vx_std 0.15`, `vy_std 0.06`, `wz_std 0.30` |
| Gia tốc MPPI | x ±1.8, y ±1.2, `az_max 2.2` |
| Smoother | max `[0.30, 0.18, 1.00]`, min `[-0.15, -0.18, -1.00]`, tăng `[1.5, 1.2, 2.4]`, giảm `[-1.5, -1.2, -2.4]` |
| Trọng số critic | PathAngle 18, PathFollow 12, Goal 8, PreferForward 8, PathAlign 6, Twirling 5, Cost 4, Constraint 4, GoalAngle 2.5 |
| Chạy đầu hướng theo đường | PathAngle `threshold_to_consider 0.8`, `max_angle_to_furthest 0.15` |
| Đích | sai số 0.20 m và 0.50 rad |
| Báo kẹt | 8 giây không đi được 0.25 m hoặc xoay 0.25 rad |
| Costmap | ô 0.03 m, `inflation_radius 0.22`, `cost_scaling_factor 8.0` |
| Footprint | 0.255 x 0.220 m, đệm 0.02 m |
| Collision Monitor | dừng trước va chạm 0.35 giây, tối thiểu 8 điểm |
| Critic AI | `max_age 0.60`, `separation 0.65`, `passing_separation 0.45`, `deceleration 0.30` |

- `vy_std 0.06` cố ý nhỏ để robot chỉ đi ngang khi cần.
- TwirlingCritic dùng `cost_power` và `cost_weight`. Nav2 bỏ qua tên cũ `twirling_cost_*`.
- `first_navigation.yaml`, `first_navigation_pwm45.yaml` và `rviz_navigation.yaml` là profile chạy chậm riêng. Không chép số từ đó sang file chính.

`control_owner.yaml` dùng chung cho SLAM, navigation và web bridge:

| Trục | Tối đa | Nhỏ nhất khi chạy | Vùng chết |
|---|---|---|---|
| vx | 0.88 | 0.08 | 0.02 |
| vy | 0.88 | 0.35 | 0.02 |
| wz | 4.40 | 1.20 | 0.05 |

`command_timeout_s 1.00`, `preserve_curvature true`. Mức nhỏ nhất bù ma sát, không phải tốc độ mong muốn.

## 6. Cảm biến, định vị và nhận diện

| Thành phần | Cấu hình |
|---|---|
| Cổng | ESP32 `/dev/dynamuhsim_base` (`ros2/udev/99-dynamuhsim-base.rules`, khớp theo serial của board), LiDAR `/dev/rplidar` |
| RPLIDAR C1 | `Standard`, frame `laser_frame`, đặt tại x 0.060, cao 0.240 m, yaw π |
| D435i | RGB và depth 640x480 15 Hz, bật `align_depth`, x 0.075, cao 0.210 m |
| IMU | x 0.005, cao 0.140 m, frame `imu_link` |
| EKF | 50 Hz, `sensor_timeout 0.1`, `imu0_queue_size 50`, chỉ lấy vx, vy, wz từ bánh và wz từ IMU |
| AMCL | `OmniMotionModel`, laser 0.12 đến 8.0 m, cập nhật mỗi 0.15 m hoặc 0.15 rad |
| SLAM | ô 0.03 m, đi tối thiểu 0.12 m, tìm vòng lặp trong 1.5 m |
| Robot thật | `odom_source:=wheel_ekf`. `start_web_nav.sh`, `start_web_robot.sh` và `start_social_demo.sh` đã đặt sẵn |
| Nhận diện người | YOLO26n FP16, ngưỡng 0.45, engine `~/.dynamuhsim/models/yolo26n_fp16.engine` |
| Xác nhận người | từ 0.45, hạ xuống dưới 0.25 |

- IMU 100 Hz, encoder 20 Hz, EKF 50 Hz. Linorobot2 cũng chạy EKF 50 Hz với IMU 50 Hz, TurtleBot3 (OpenCR) gửi IMU 200 Hz.
- `sensor_timeout` tính cho mọi cảm biến gộp lại. Khi chỉ mất IMU, EKF vẫn chạy bằng tốc độ bánh và không báo lỗi, nên phải xem `imu_status`.
- Bộ đệm IMU và EKF trong odometry thích nghi tính theo số mẫu. Đổi tần số thì phải đổi theo để giữ cùng khoảng thời gian.
- YOLO và STGCNN chạy TensorRT trên GPU, không tự chuyển sang CPU. Đổi phiên bản TensorRT thì build lại engine và build sạch `dynamuhsim_perception`.
- Chức năng chụp ảnh biển phòng gửi OCR đã bỏ vì không dùng. Không lấy lại phần này khi gộp nhánh khác. Đánh dấu phòng và đi tới phòng vẫn giữ.
- `TimedGrid` đã đổi kiểu. Chạy `bash setup_social.sh` sau khi đổi từ nhánh cũ sang.

## 7. Mạng và thứ tự chạy

- `ROS_AUTOMATIC_DISCOVERY_RANGE` mặc định `LOCALHOST` trong các script web và demo. Chỉ đặt `SUBNET` ở mọi terminal khi cần RViz từ laptop.
- Thứ tự: `./start_web_nav.sh`, rồi `bash ~/pbl6-web-bridge/jetson_bridge/start.sh`, rồi `./run.sh` trên laptop.
- Chỉ một nguồn được phát `/dynamuhsim/cmd_vel`. Khi chạy web, dùng `external_command_owner:=true`.

## 8. Chưa kiểm chứng trên robot thật

- Firmware 460800 đã chạy trên ESP32 thật ngày 24/12/2026: Agent, đồng bộ giờ và encoder đạt, nhưng IMU không trả lời I2C (`PROBE_NACK_ADDR`).
- Bản IMU 100 Hz và 921600 baud mới build và qua test mô phỏng. **Chưa nạp và chưa đo trên ESP32 thật.**
- Mecanum lai mới thử trong mô phỏng. AI tránh người, cả V3 lẫn V4, khi đang chạy chưa thử với người thật.
- IMU từng báo `PROBE_NACK_ADDR` khi bật nguội. Nguồn, dây và chip chưa được loại trừ.

## 9. Kiểm tra trước khi commit

```bash
python3 microros/tests/run_tests.py                       # chính sách firmware và baud
~/.platformio/penv/bin/pio run -e esp32s3_microros        # build, không nạp
python3 -m pytest server/tests/test_imu_freshness.py      # driver IMU, cần server/requirements*.txt
```

`run_tests.py` yêu cầu `src/`, `server/` và `platformio.ini` đã commit.
