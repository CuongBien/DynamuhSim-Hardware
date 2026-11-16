# Chạy firmware chính và điều khiển web

Đầu ra motor của firmware chính đã được cho phép theo xác nhận thử phần cứng
của người vận hành. Khi boot vẫn PWM=0. Chỉ MOVE mới, còn TTL, thuộc phiên
điều khiển đã đồng bộ STOP mới được áp dụng.

MotorDriver được dùng chung với motor-sequence, không cần thay PWM API hay GPIO.
Cấu hình `include/config/settings.h`: PWM 1 kHz/8 bit, motor FL/FR/RL/RR,
`MOTOR_CONFIGS` dùng FL/RL `invertDirection=true`, FR/RR `false` theo quan sát
chiều lăn tiến thực tế của người vận hành (điện -+-+).
Bài test chạy một chiều chưa chứng minh chiều tiến của cả robot. Nếu một bánh
sai chiều, đổi boolean cuối của đúng dòng FL/FR/RL/RR trong `MOTOR_CONFIGS`.
Không đổi GPIO. Mixer đang giả định bánh Mecanum lắp kiểu X, thứ tự vật lý
FL/FR/RL/RR; cần thử tiến, dịch và xoay để xác nhận trên robot.

## Chạy server và nạp firmware chính

Chạy từ thư mục project. Dừng server cũ bằng Ctrl+C rồi khởi động lại bản mới
trước khi nạp firmware: telemetry đã thêm `applied_pwm` và `stop_reason`.
SSID/password/host/token vẫn lấy từ `include/config/network_secrets.h`;
backend đọc token tương ứng từ `server/.env`. Không chép secrets vào tài liệu.

```sh
.venv/bin/uvicorn server.main:create_app --factory --host 0.0.0.0 --port 8000 --workers 1 --no-proxy-headers --no-access-log --env-file server/.env
```

Terminal khác, thoát Serial Monitor cũ trước khi upload:

```sh
~/.platformio/penv/bin/pio device list
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1 -t upload
~/.platformio/penv/bin/pio device monitor -e esp32-s3-devkitc-1 --baud 115200
```

PIO tự dò khi chỉ có một board. Nếu có nhiều cổng, chọn đúng cổng từ device
list bằng tùy chọn `--upload-port` hoặc `--port`; số ttyACM có thể thay đổi.
Không cần upload filesystem: HTML/JS được Ubuntu phục vụ.
Mở `http://192.168.1.19:8000` nếu host chưa đổi, tải lại bằng Ctrl+Shift+R.

## Thử khi kê bánh khỏi mặt đất

Xác minh nguồn motor phù hợp, GND chung, có công tắc ngắt nguồn trong tầm tay.
Giữ tốc độ ban đầu 25%, thử từng thao tác ngắn:
STOP → giữ tiến → thả → giữ lùi → thả → dịch trái/phải → thả → xoay trái/phải.
Space hoặc STOP phải dừng; đổi tab, mất focus hoặc mất pointer capture cũng
hủy thao tác. Cần nhấn mới sau reconnect; không giữ phím để tự chạy lại.

Browser gửi heartbeat thật mỗi 100 ms khi giữ nút. Backend TTL mặc định 300 ms;
poll lặp cùng sequence không gia hạn. ESP32 lấy deadline từ thời điểm bắt đầu
request, trừ cả độ trễ truyền, không so đồng hồ Ubuntu với millis().
Task motor ưu tiên 4 chạy mỗi 5 ms, độc lập HTTP (task ưu tiên 2), IMU/Serial
(Arduino loop). Policy giới hạn TTL tối đa 400 ms, không tắt watchdog hệ thống.

Để thử mất kết nối: khi bánh được kê cao và đang giữ một lệnh, dừng server
bằng Ctrl+C ở terminal server. Firmware phải ngắt đầu ra theo lỗi truyền thông
hoặc deadline hiện hành, tối đa 500 ms từ lệnh hợp lệ cuối. Thử tương tự khi
mất Wi-Fi. Khởi động lại server/mạng: bánh phải giữ dừng cho tới lần giữ mới.
Đánh giá deadline bằng log `[CONTROL] at_ms`, `remaining_ms`, `applied_pwm`,
không dựa vào màu online trên dashboard (timeout online là 2 giây).
Thời gian lập lịch RTOS và dừng trên phần cứng vẫn cần đo thực tế.

## Telemetry và phần chưa xác minh

- `requested_command` là ý định browser/backend. `state` là báo cáo ESP32,
  không đổi thành MOVING chỉ vì đã nhận MOVE. Khi telemetry cũ: UNKNOWN.
- `commanded_speed` là mục tiêu logic; `applied_pwm` là duty có dấu cuối cùng
  phần mềm ghi tới driver, gồm 0 trong khoảng chờ đổi chiều. Đây không phải
  phép đo điện áp, dòng điện hoặc tốc độ bánh. Dashboard hiển thị applied PWM.
- IP/uptime có thể giữ lại cùng nhãn tuổi dữ liệu khi telemetry chậm nhưng
  heartbeat còn mới. PWM/IMU/RPM quá hạn bị bỏ, không giả lập dữ liệu.
- `stop_reason` từ task motor và `error` giải thích vì sao đang dừng.
- IMU dùng SDA16/SCL17, xác minh WHO_AM_I=0xEA trước begin, chờ thêm 250 ms
  bằng millis sau begin và không reset lần hai trong fallback sáu trục.
  Log phần cứng trước đó chỉ đọc được ngắt quãng, địa chỉ đổi 0x68/0x69;
  chưa khẳng định đã xử lý nguyên nhân. Mất IMU không chặn điều khiển thủ công.
- Encoder firmware chính vẫn DISABLED, mapping -1, số đếm/vòng 0.
  Cờ xác nhận trong bài test encoder là cấu hình riêng, không tự chuyển vào
  firmware chính. RPM=null cho tới khi có tích hợp/hiệu chuẩn hợp lệ.
- Chưa chứng minh nguyên nhân mọi timeout HTTP trên LAN. Giữ connection reuse,
  modem sleep off, timeout hữu hạn và backoff có sẵn; không tăng timeout/TTL.
  Mỗi lỗi thật vẫn STOP và đồng bộ lại bằng STOP với cùng device session;
  polling thành công liên tục không đổi session/epoch.

## Kiểm chứng phần mềm

Các test backend dùng dữ liệu giả lập trong test, không gửi MOVE tới robot:

```sh
.venv/bin/python -m pip install -r server/requirements-dev.txt
timeout 90s .venv/bin/python -m pytest -q server/tests/test_gateway.py server/tests/test_device_liveness.py server/tests/test_firmware_contract.py server/tests/test_web_motor_output.py
timeout 15s node server/tests/test_frontend.cjs
```

Build thành công và host test không chứng minh chiều bánh, mức điện áp,
độ trễ Wi-Fi hoặc deadline thực trên robot. Các bài test phần cứng vẫn giữ nguyên.

## File thay đổi trong lượt tích hợp

- `include/config/settings.h`: cho phép đầu ra theo xác nhận phần cứng.
- `include/communication/types.h`, `src/main.cpp`,
  `src/communication/device_client.cpp`: snapshot PWM đã áp dụng/lý do dừng.
- `include/drivers/imu_driver.h`, `src/drivers/imu_driver.cpp`: nhận diện thật,
  lịch chờ sau begin, bỏ reset dư, kiểm tra mẫu hữu hạn.
- `server/models/schemas.py`, `server/services/robot_service.py`,
  `server/services/telemetry_service.py`: hợp đồng telemetry và độ mới dữ liệu.
- `server/static/app.js`, `server/static/index.html`: hiển thị PWM đã áp dụng,
  phân biệt yêu cầu/trạng thái và chặn bắt đầu khi tab ẩn; CSS giữ nguyên.
- `server/tests/motor_pipeline.cpp`, `server/tests/test_device_liveness.py`,
  `server/tests/test_frontend.cjs`, `server/tests/test_web_motor_output.py`:
  kiểm thử đường điều khiển và telemetry.
- `server/WEB_CONTROL.md`: hướng dẫn này.

Không tìm thấy AGENTS.md tại project/các thư mục liên quan và các thư mục cha.
Lệnh git diff báo thư mục hiện tại không phải Git repository; đã lưu bản trước
sửa của các file liên quan tại `/tmp/dynamuhsim-web-before` để đối chiếu,
không ghi đè hay khôi phục thay đổi đang có bằng Git.

Kiểm chứng lượt tích hợp: 41 test backend/policy/driver PASS (3,53 giây);
frontend Node PASS. `.venv` thiếu pytest/httpx, đã cài riêng vào thư mục tạm
`/tmp/dynamuhsim-web-test-deps`, không đổi môi trường chạy server.
TestClient bị treo tại portal asyncio trong sandbox; cùng bộ test chạy ngoài
sandbox với timeout 60 giây đã hoàn thành. Không chạy uvicorn/Serial Monitor,
không upload hay gửi lệnh tới thiết bị thật.

Build firmware chính đúng một lần: SUCCESS, environment `esp32-s3-devkitc-1`,
97,70 giây; RAM 48.680 byte (14,9%), flash 1.141.144 byte (34,1%).
