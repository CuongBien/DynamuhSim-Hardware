# Ubuntu gateway — Phase 3

Đã có backend/frontend và client ESP32 STA/polling/telemetry. Đọc [cấu hình và kiểm tra Phase 3](../docs/phase3.md) trước khi nạp: điền `include/config/network_secrets.h` (ignored), dùng token trùng backend và giữ `MOTOR_OUTPUT_ENABLED=false` cho lần thử mạng/IMU đầu. Chưa upload hoặc kiểm thử trên robot thật. Không có AP/HTTP/LittleFS trên ESP32; pinout và MotorDriver giữ nguyên.

## Chạy trên Ubuntu

Tại thư mục gốc project, Python 3.10 trở lên:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r server/requirements.txt
```

Tạo secret lần đầu (lệnh không in token và từ chối ghi đè file có sẵn):

```sh
.venv/bin/python - <<'PY'
import secrets
with open('server/.env', 'x') as config:
    config.write('DYNAMUHSIM_DEVICE_TOKEN=' + secrets.token_urlsafe(32) + '\n')
PY
chmod 600 server/.env
.venv/bin/uvicorn server.main:create_app --factory --host 0.0.0.0 --port 8000 --workers 1 --no-proxy-headers --no-access-log --env-file server/.env
```

Mở `http://<IP-LAN-Ubuntu>:8000/`. Máy chạy browser và ESP32 tương lai phải cùng LAN tin cậy; `0.0.0.0` là địa chỉ bind, không phải URL để cấu hình ESP32. Không dùng 127.0.0.1 làm SERVER_HOST trong firmware. `SERVER_HOST`, SSID/password và token được cấu hình trong `include/config/network_secrets.h` (ignored); có mẫu `.example`, host hiện là 192.168.1.19, port 8000. File cục bộ cần được điền thông tin thật, không commit.

Không bật nhiều worker hoặc reload: command store đang ở RAM một process, server ID/epoch đổi mỗi lần restart. Mặc định chỉ chấp nhận client loopback, RFC1918 và IPv6 ULA. Có thể giới hạn đúng subnet bằng `DYNAMUHSIM_TRUSTED_NETWORKS=127.0.0.0/8,192.168.1.0/24` trong `.env`. Không mở port ra Internet; chỉ cho firewall cho phép subnet cần dùng, không thay firewall tự động. Token thiết bị không nằm trong frontend và không có mặc định hoạt động. Với HTTP thường, token không được mã hóa trên đường truyền; chỉ sử dụng LAN tin cậy theo phạm vi hiện tại.

## Endpoint đã có

| Endpoint | Vai trò |
|---|---|
| GET `/api/status` | ESP32 online, trạng thái được thiết bị báo, IP, uptime, epoch, lệnh yêu cầu |
| GET `/api/imu` | Timestamp thiết bị, tuổi mẫu, valid/connected, sáu trục và từ kế; giá trị không hợp lệ là null |
| GET `/api/motors` | PWM thiết bị báo theo FL/FR/RL/RR, RPM chỉ khi encoder_valid |
| POST `/api/move` | Một heartbeat chuyển động hợp lệ, không trực tiếp ghi GPIO |
| POST `/api/stop` | STOP toàn cục, vô hiệu hóa epoch cũ; không yêu cầu device online |
| GET `/api/health` | Version backend, uptime, lỗi; báo client firmware đã triển khai (không đồng nghĩa thiết bị online) |
| GET `/api/device/command?device_session=<UUID>` | Thiết bị polling, yêu cầu bearer token |
| POST `/api/device/telemetry` | Báo dữ liệu thật, yêu cầu bearer token và session đã poll |
| WS `/ws/telemetry` | Snapshot status/imu/motors mỗi khoảng 100 ms |

OpenAPI/schema tại `/docs` và `/openapi.json`. GET trạng thái/telemetry không gia hạn lệnh. POST có Origin khác host bị chặn; không bật CORS. Device API yêu cầu `Authorization: Bearer <DYNAMUHSIM_DEVICE_TOKEN>`.

Body `/api/move`:

```json
{"direction":"FORWARD","speed":25,"control_epoch":"<UUID từ status>","hold_id":"<UUID mới cho mỗi lần nhấn>","client_seq":1}
```

`direction`: FORWARD, BACKWARD, STRAFE_LEFT, STRAFE_RIGHT, ROTATE_LEFT, ROTATE_RIGHT, STOP. Speed là số nguyên 0–100; STOP yêu cầu 0. Heartbeat cùng lần giữ tăng `client_seq`; client khác bị từ chối khi một hold còn sở hữu điều khiển. STOP luôn có thể hủy hold. Sai schema: 422, heartbeat cũ/xung đột: 409, thiết bị offline: 503, sai auth: 401, ngoài LAN/sai Origin: 403. Không trả 200 cho lệnh sai.

Command trả về: `{server_id, seq, control_epoch, direction, speed, valid_for_ms}`. Server dùng TTL 300 ms, trả **thời gian còn lại**, không gia hạn khi ESP32 poll. Trình duyệt giữ nút gửi 100 ms, thả/mất focus/đổi tab/mất kết nối gửi STOP. Xoay dùng Q/E. Sequence chỉ so sánh trong cùng server ID; epoch đổi khi STOP/timeout/session mới, heartbeat cũ không được tự đổi epoch rồi tiếp tục.

Telemetry bắt buộc có `device_session`, `telemetry_seq` tăng dần, `uptime_ms`, `state`, `imu`, `motors` (đủ FL/FR/RL/RR), tùy chọn `ip`/`error`. IMU cần `connected`, `valid`, `last_update` (millis thiết bị), `age_ms`, các trục m/s², deg/s; từ kế µT cần `mag_valid` và `mag_age_ms`. Mỗi motor báo `commanded_speed` −255..255, `encoder_valid` và `rpm` nếu đã đo. Backend cộng thời gian lưu cache vào tuổi mẫu, không so trực tiếp millis ESP32 với đồng hồ Ubuntu. Timestamp/tuổi gốc do thiết bị cung cấp; Phase 3 phải tính đúng và loại POST bị trễ. Không dùng trị số trong fixture test làm telemetry mặc định.

Phiên thiết bị là UUID mới mỗi lần boot; reconnect HTTP/Wi-Fi giữ session và sequence telemetry. Poll phục hồi thêm `require_stop=true` vào endpoint hiện có để hủy MOVE/epoch cũ mà không xóa telemetry. Sau STOP hợp lệ, polling bình thường bỏ cờ này. Firmware trừ độ trễ HTTP, loại sequence/response cũ, hủy generation khi lỗi HTTP/Wi-Fi và giới hạn TTL địa phương 400 ms, task motor kiểm tra 5 ms. Có test policy giả lập; **chưa đo timing trên ESP32 thật**.

## Motor được nhận lệnh nhưng không quay

Thông báo `Motor output disarmed: verify hardware before enabling` được tạo trong `src/main.cpp`, truyền qua telemetry thật tới backend rồi frontend. Cờ `include/config/settings.h`: `MOTOR_OUTPUT_ENABLED=false` có chủ đích buộc PWM bằng 0, ngay cả khi `command=FORWARD` đã hợp lệ. IMU unavailable không nằm trong điều kiện khóa motor. Không có cơ chế arm qua web trong phiên bản hiện tại.

Lệnh đi qua ba mức riêng: browser yêu cầu MOVE; firmware chấp nhận JSON/seq/TTL và tạo PWM yêu cầu; task motor chỉ ghi PWM khi ready/generation/deadline và cờ output cùng hợp lệ. HTTP 200 hoặc `command_accepted` không chứng minh có PWM khác 0, cũng không chứng minh bánh đã quay.

Log `[SERVER]` có thêm `command=...`. Chuyển loại lệnh/tốc độ không bị giới hạn mất bởi cửa sổ log 5 giây. Log `[CONTROL]` khi loại lệnh, PWM hoặc lý do dừng đổi gồm `at_ms`, `command`, `seq`, `remaining_ms`, `armed`, `arm_reason`, `requested_pwm`, `applied_pwm`, `stop_reason`; thứ tự bánh là **FL,FR,RL,RR**. `applied_pwm` là PWM điện có dấu cuối cùng driver ghi, bằng 0 trong deadtime đảo chiều; không phải phép đo điện áp, dòng hoặc RPM. Cờ đảo chiều có thể làm dấu applied khác requested. Telemetry `commanded_speed` vẫn là mục tiêu logic sau khóa an toàn, không đổi schema.

Task motor gửi log vào queue 64 bản ghi bằng thao tác không chờ; Arduino loop in log, không thêm task điều khiển mới. Chuyển MOVE/STOP trong cùng 5 giây vẫn được ghi. Nếu Serial/I2C làm phía đọc log chậm đến mức queue đầy, có cảnh báo `diagnostic_queue_overflow lost=...`; watchdog không chờ và không tắt vì log. `at_ms` là thời điểm lấy trạng thái, có thể sớm hơn lúc dòng được in. Không so đồng hồ này trực tiếp với timestamp Ubuntu.

Chỉ sau khi đã kiểm tra nguồn motor/ESP32, mức logic, GND chung, jumper EN của L298N, hướng quay từng bánh và công tắc ngắt nguồn, người vận hành mới tự đổi **`MOTOR_OUTPUT_ENABLED = true`** trong `include/config/settings.h`, build và nạp lại. Mặc định trong project vẫn là false; không có tự động chạy hoặc tự arm. Chưa xác minh các điều kiện điện này trên robot.

Thử thủ công, robot được kê chắc chắn và cả bốn bánh khỏi mặt đất, để sẵn ngắt nguồn:

1. Khi chưa bật output, đặt 25%, giữ Tiến 2 giây rồi thả. Dự kiến thấy `command=FORWARD`, `requested_pwm=63,63,63,63`, `armed=false`, `applied_pwm=0,0,0,0`, `stop_reason=Motor output disarmed`. Thả nút phải thấy STOP hoặc lease hết hạn, applied vẫn 0.
2. Chỉ sau kiểm tra phần cứng và bật cờ thủ công, thử lại ở 25%. Với cấu hình đảo chiều mặc định false, khi MOVE còn hạn dự kiến `armed=true`, `requested_pwm=63,63,63,63`, `applied_pwm=63,63,63,63`. Thả nút phải thấy `command=STOP`, `applied_pwm=0,0,0,0`, `stop_reason=Command STOP`; nếu STOP bị mất/trễ thì lease địa phương phải tự dừng. HTTP lỗi có thể dừng sớm và yêu cầu thả/nhấn lại, không tự chạy tiếp.
3. Nếu applied khác 0 nhưng bánh không quay, đo PWM/IN ở L298N, điện áp motor khi có tải và kiểm tra driver/dây. Nếu applied vẫn 0, đọc `stop_reason`, armed, seq và TTL trước khi thay đổi phần cứng. Không tăng TTL hoặc bỏ khóa để ép chạy.

```sh
~/.platformio/penv/bin/pio run -j 1
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/ttyACM1
```

Đóng Serial Monitor trước khi tự upload và kiểm tra lại tên cổng nếu USB đổi. Các lệnh kiểm thử tự động không upload, không gửi MOVE tới robot và không đo PWM thực tế. HTTP read timeout 500 ms vẫn có thể tạo `-11` quanh 514 ms; handler backend, tổng thời gian HTTP và RSSI đã có log riêng. Chưa xác định nguồn trễ LAN hoặc lỗi WHO_AM_I từ log hiện có; không sửa sâu IMU, GPIO, điện áp hoặc timeout ở lượt chẩn đoán motor này.

Kết quả lượt sửa chẩn đoán motor: 39 test backend/native pass (4,03 s), một cảnh báo deprecation Starlette/AnyIO; test frontend và test MotorDriver cũ đều pass. Test mới `server/tests/motor_pipeline.cpp` nối policy và driver thật với GPIO/clock giả lập, kiểm tra disarmed, hết lease khi không có HTTP hoàn tất, generation cũ, STOP, reconnect và deadtime. Đây là kiểm chứng phần mềm, không phải đo deadline RTOS hoặc tín hiệu điện trên ESP32. Build duy nhất `pio run -j 1` thành công trong 56,09 s; RAM 48.656 byte, flash 1.138.372 byte. Git diff không khả dụng vì workspace hiện tại không phải Git repository.

File sửa trong lượt này: `src/main.cpp` (queue log, state theo PWM đã ghi); `include/communication/types.h`, `include/communication/command_lease.h`, `src/communication/command_lease.cpp` (giữ loại lệnh/seq để trace); `include/communication/device_client.h`, `src/communication/device_client.cpp` (log loại lệnh, không suppress chuyển MOVE/STOP); `include/drivers/motor_driver.h` (accessor chỉ đọc applied PWM, không đổi thuật toán driver); `server/tests/motor_pipeline.cpp`, `server/tests/test_firmware_contract.py` (regression); `server/README.md` (chẩn đoán/cách thử). Cấu hình disarm, driver `.cpp`, pinout, IMU, frontend và xử lý backend được giữ nguyên.

## Kiểm thử không cấp nguồn motor

```sh
.venv/bin/python -m pip install -r server/requirements-dev.txt
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest server/tests -q
node --check server/static/app.js
node server/tests/test_frontend.cjs
.venv/bin/python -m server.tests.smoke_server
```

TestClient đóng vai thiết bị: xác thực, poll, gửi fixture telemetry, nhận lệnh, ngừng heartbeat, reconnect/restart; clock giả lập chỉ dùng trong test. Biến `PYTEST_DISABLE_PLUGIN_AUTOLOAD` tránh tự tải plugin ROS từ môi trường Ubuntu, không thay đổi ROS. Test frontend dùng DOM/network mock, chưa xác minh hiển thị bằng browser thật. Native test kinematics/command lease dùng C++ firmware thực tế và cần g++; backend không tính động học thay firmware.

Build firmware kiểm tra: `pio run`. Không cần `buildfs`/`uploadfs`. Chưa thực hiện nạp firmware hoặc xác minh timing điện, motor, Wi-Fi/server thật; xem [kiến trúc](../docs/architecture.md) và [debugging](../docs/debugging.md).
