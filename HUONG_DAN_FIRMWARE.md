> **Phiên bản AP/HTTP cũ — không áp dụng cho firmware Phase 2 hiện tại.** Frontend đã chuyển sang Ubuntu; firmware không có AP, HTTP hoặc filesystem. Xem [hướng dẫn Ubuntu](server/README.md) và [kiến trúc hiện tại](docs/architecture.md). Các lệnh AP/uploadfs/curl trong tài liệu lịch sử dưới đây không còn dùng được.

# DynamuhSim — firmware ESP32-S3 và web

## Cấu hình và phạm vi

`src/main.cpp` dùng Arduino, WebServer, LittleFS và [SparkFun ICM-20948 1.3.2](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary/tree/v1.3.2); không thay đổi Jetson/ROS 2 và chưa đọc encoder/PID. PlatformIO khóa Espressif32 8.0.0, dùng API LEDC của Arduino-ESP32 3.x. `include/config/pins.h` chứa mapping GPIO; `include/config/settings.h` chứa Wi-Fi, PWM, `invertDirection` và chế độ thử bánh. `include/RobotConfig.h` chỉ còn là header chuyển tiếp. HAL động cơ ở `include/drivers/motor_driver.h` và `src/drivers/motor_driver.cpp`. Pinout khớp `DynamuhSim_Tang1_SoDoNoiChan.md`:

| Bánh | L298N | PWM / IN1 / IN2 |
|---|---|---|
| FR | #1 A | 12 / 4 / 5 |
| RR | #1 B | 13 / 6 / 7 |
| FL | #2 A | 14 / 8 / 9 |
| RL | #2 B | 15 / 10 / 11 |

Chiều dương nghĩa là bánh lăn robot về trước. Đặt `invertDirection=true` riêng bánh có chiều thực tế ngược. Mặc định tất cả `false` chỉ là cấu hình ban đầu, cần hiệu chỉnh trên robot thật. Công thức dịch ngang giả định bánh Mecanum lắp kiểu X khi nhìn từ trên: thứ tự FL/FR/RL/RR, trái `− + + −`, phải `+ − − +`. Nếu bố trí con lăn khác, cần kiểm tra lại cách lắp trước khi chạy.

## Xác minh phần cứng trước khi cấp nguồn

Đối chiếu sơ đồ phần cứng đã cung cấp. Đo cấu hình/điện áp hộp pin và nguồn 12 V/5 V; không coi hộp 4 viên 18650 là nguồn 12 V an toàn. Xác minh BMS, dòng tải, mass chung, nguồn logic/jumper `5V-EN` của đúng module L298N. Tháo jumper ENA/ENB để ESP32 điều khiển PWM. Xác minh đúng biến thể board ESP32-S3 và chân S/V/G của extension board.

IMU: SDA=GPIO16, SCL=GPIO17, bus 100 kHz. Phải xác minh nguồn và chuyển mức trên breakout: chip ICM-20948 có logic khoảng 1,8 V, không mặc định chịu được I²C 3,3 V. Xác minh NCS/CS và AD0 theo sơ đồ breakout. Firmware dò 0x68 rồi 0x69, thử lại khi mất IMU.

Firmware giữ EN=0 ngay đầu `setup()`. Trong reset/bootloader, GPIO có thể ở trạng thái trở kháng cao: để bảo đảm động cơ không tự chạy ngay khi cấp nguồn/reset, dùng điện trở kéo xuống ENA/ENB phù hợp (ví dụ 10 kΩ), tháo jumper EN và đo xác nhận trước khi nối nguồn motor. Phần mềm không bảo đảm mức GPIO trước khi CPU chạy. Có công tắc ngắt nguồn động cơ độc lập.

## Build và nạp

Chạy tại thư mục project, trong terminal PlatformIO (nếu `pio` chưa nằm trong PATH, dùng `~/.platformio/penv/bin/platformio`):

```sh
pio run
pio run -t buildfs
pio device list
pio run -t upload --upload-port /dev/ttyACM0
pio run -t uploadfs --upload-port /dev/ttyACM0
pio device monitor --port /dev/ttyACM0 --baud 115200
```

Thay cổng bằng cổng thật; có thể là `/dev/ttyUSB0` hoặc COM trên Windows. Chọn đúng USB UART/native USB và BOOT/RESET theo board thực tế. Chưa xác minh biến thể flash/PSRAM nên firmware giữ cấu hình board `esp32-s3-devkitc-1`, không bật PSRAM hoặc đổi sơ đồ phân vùng. Kiểm tra biến thể board trước khi nạp. Upload filesystem ghi lại vùng filesystem; nạp lại mỗi khi sửa `data/index.html`. Firmware không tự format filesystem nếu mount thất bại.

Sau khi reset, kết nối Wi-Fi **DynamuhSim**, mật khẩu **DynamuhSim2026**, mở **http://192.168.4.1/** (IP thực tế cũng in qua Serial). Đổi mật khẩu trong `include/config/settings.h` trước khi dùng. AP có mật khẩu; API không có đăng nhập riêng, thiết bị đã vào AP đều có thể gửi lệnh nên chỉ dùng một bộ điều khiển tại một thời điểm.

Giữ nút hoặc W/A/S/D, phím mũi tên để chạy; thả để dừng, Space/STOP để dừng. Thanh trượt mặc định 25%, giới hạn giao diện 10–60%; API chấp nhận 0–100%. Web gửi nhịp lệnh 120 ms, có timeout yêu cầu và chỉ một lệnh đang gửi. Sau lỗi phải nhấn lại để chạy. Watchdog chỉ được làm mới bởi POST điều khiển hợp lệ, dừng sau 400 ms không có lệnh; task động cơ kiểm tra mỗi 5 ms, độc lập xử lý web/I²C. Khi đổi chiều, MotorDriver giữ PWM=0 ít nhất 5 ms và chờ tick điều khiển tiếp theo, không dùng delay(). Dừng là EN=0 (thả trôi), không bảo đảm robot dừng cơ học trong 500 ms. STOP web không thay thế ngắt nguồn vật lý.

## Hợp đồng API

- `POST /api/move`, `Content-Type: application/json`, body `{"direction":"forward","speed":25}`. Các hướng: `forward`, `backward`, `left`, `right`, `stop`; `speed` là số nguyên 0–100. Thành công: `{"ok":true}`. Sai lệnh/JSON/tốc độ: HTTP 400 và yêu cầu dừng, không gia hạn watchdog; sai phương thức: 405. Không khởi tạo được task động cơ: 503, không cho chạy.
- `GET /api/status`: `ok`, `imu_ok`, `filesystem_ok`, `watchdog_ms`, `wheel_test_enabled`, `uptime_ms`. Poll API trạng thái/IMU không gia hạn watchdog.
- `GET /api/imu`: `ok`, `address` (104/105 tương ứng 0x68/0x69, 0 nếu chưa khởi tạo), `age_ms`, `ax/ay/az` (m/s²), `gx/gy/gz` (°/s), `mx/my/mz` (µT). Mất IMU/đọc lỗi/quá 300 ms không có mẫu: `ok:false`, các trục `null`; từ kế không có mẫu hợp lệ hoặc overflow/quá hạn: `mx/my/mz:null`. Không tạo mẫu giả. Trục là trục cảm biến, chưa hiệu chuẩn/đổi sang hệ trục robot; gia tốc có trọng lực.

Nếu khởi tạo đầy đủ thất bại nhưng xác minh ID và cấu hình gia tốc/con quay thành công, firmware đọc sáu trục và để từ trường `null`. Chế độ này được ghi trong Serial; muốn thử khởi tạo từ kế lại sau khi sửa phần cứng, reset ESP32. Việc mất toàn bộ IMU vẫn được dò lại tự động.

## Thử riêng từng bánh, robot kê chắc và bánh không chạm đất

1. Ngắt nguồn motor, kiểm tra dây/nguồn như trên. Đặt `WHEEL_TEST_ENABLED=true` trong `include/config/settings.h`, build/nạp lại. Không có bài thử tự chạy lúc khởi động.
2. Kết nối AP, từ terminal máy tính gửi một xung thấp (bắt đầu 10%, không vượt 25% trong chế độ thử):

   ```sh
   curl --max-time 1 http://192.168.4.1/api/move -H 'Content-Type: application/json' -d '{"direction":"forward","speed":10,"wheel":"FR"}'
   curl --max-time 1 http://192.168.4.1/api/move -H 'Content-Type: application/json' -d '{"direction":"stop","speed":0}'
   ```

   Mỗi lệnh chạy đơn tự hết hạn sau khoảng 400 ms nếu không gửi tiếp. Nếu không đủ quan sát, lặp lại thủ công từng xung; không giữ nguồn khi bánh bị kẹt. Không tăng PWM tùy tiện để thắng kẹt cơ khí.
3. Thử lần lượt **FR → RR → FL → RL**, mỗi lần chỉ một bánh. Xác nhận đúng bánh và chiều lăn về trước; dùng `backward` kiểm tra ngược. Sai chiều thì ngắt nguồn, đổi `invertDirection` của đúng bánh, nạp lại; sai vị trí thì kiểm tra dây/mapping.
4. Đặt `WHEEL_TEST_ENABLED=false`, nạp lại. Thử tiến/lùi rồi dịch trái/phải ở PWM thấp khi vẫn kê cao; kiểm tra dấu từng bánh theo bảng. Sau khi xác nhận mới thử mặt đất ở vùng trống có ngắt nguồn sẵn.
5. Kiểm tra dừng: thả nút, Space, STOP, đổi tab, mất focus, tắt Wi-Fi. Gửi duy nhất một lệnh curl không STOP và đo PWM EN về 0 trong tối đa 500 ms bằng logic analyzer/oscilloscope. Giữ kết nối chậm hoặc ngắt IMU cũng phải không ảnh hưởng watchdog. Đo EN khi bật nguồn/reset/bootloader để xác minh điện trở kéo xuống.
6. Quan sát `/api/imu`: khi đứng yên, độ lớn gia tốc gần 9,81 m/s²; đổi hướng cảm biến để kiểm tra trục. Khi tắt nguồn/ngắt dây để thử mất IMU, ngắt nguồn robot trước thao tác dây, rồi bật lại và xác nhận `null`, không hiển thị số đo cũ. Thử lại cả địa chỉ AD0 theo đúng sơ đồ breakout.

Các kiểm tra điện áp, dòng, thời gian dừng thực tế, chiều bánh, con lăn, IMU và độ tin cậy Wi-Fi cần thực hiện trên phần cứng thật; build thành công không xác nhận các điều kiện đó.

## Chuyển sang kiến trúc modular — phạm vi hiện tại

Đã tách cấu hình/kiểu chung (giai đoạn 1) và HAL MotorDriver (giai đoạn 2). Chưa tách control, IMU, encoder hoặc network; chưa bổ sung xoay/API mới. Xem [kế hoạch file](docs/architecture_plan.md) và [kiểm thử MotorDriver](docs/motor_testing.md).
