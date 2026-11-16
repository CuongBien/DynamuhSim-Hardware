# Phase 3 — ESP32 STA, polling/telemetry và chẩn đoán IMU

> Cập nhật HTTP: timeout, retry, keep-alive và phân biệt online/command freshness đã được sửa; thông số mới và kết quả kiểm thử nằm trong [http_debug.md](http_debug.md), thay thế các thông số giao tiếp cũ bên dưới.

## Cấu hình trước khi nạp

`include/config/network_secrets.h` là file cục bộ đã được tạo từ `.example` nếu chưa tồn tại, quyền 0600 và được ignore trong `.gitignore`. Không đưa file này vào commit. Điền bằng editor:

```sh
nano include/config/network_secrets.h
```

- `DYNAMUHSIM_WIFI_SSID`: Wi-Fi 2,4 GHz mà Ubuntu/ESP32 có thể liên lạc LAN.
- `DYNAMUHSIM_WIFI_PASSWORD`: mật khẩu Wi-Fi thật (không gửi lên chat/log).
- `DYNAMUHSIM_SERVER_HOST`: `192.168.1.19`, **không** thêm `http://`, đường dẫn hoặc cổng vào biến này.
- `DYNAMUHSIM_SERVER_PORT`: `8000`.
- `DYNAMUHSIM_DEVICE_TOKEN`: sao chép đúng giá trị `DYNAMUHSIM_DEVICE_TOKEN` từ `server/.env`, tối thiểu 32 ký tự. Không tạo hai token khác nhau. Token không nằm trong frontend hoặc URL/log.

Nếu thiếu SSID/token, firmware vẫn build và đọc IMU nhưng từ chối khởi động mạng, giữ STOP và in lỗi cấu hình. Không tự đoán SSID/mật khẩu. File chứa secret thực tế chưa được điền tự động. Các chu kỳ/timeout nằm trong `include/config/network.h`, không sửa logic điều khiển để đổi host.

`MOTOR_OUTPUT_ENABLED=false` trong `include/config/settings.h` là mặc định. Ở chế độ này Wi-Fi, HTTP và telemetry vẫn hoạt động, PWM cả bốn bánh luôn 0 và dashboard báo disarmed. Chỉ bật `true`, build/nạp lại sau khi đã xác minh nguồn, E-stop vật lý, pinout và chiều bánh trên robot kê cao. Công việc này không upload hoặc gửi lệnh tới robot thật.

## Chạy server và nạp

Khởi động lại FastAPI để dùng health/version Phase 3; giữ nguyên token đang cấu hình:

```sh
.venv/bin/uvicorn server.main:create_app --factory --host 0.0.0.0 --port 8000 --workers 1 --no-proxy-headers --no-access-log --env-file server/.env
```

Nếu terminal hiện đang chạy server, Ctrl+C rồi chạy lại; không mở process thứ hai trên cùng cổng. Xem [server README](../server/README.md) nếu chưa tạo venv.

Tại project root, đóng Serial Monitor trước khi upload (đổi cổng theo máy thật):

```sh
~/.platformio/penv/bin/platformio run
~/.platformio/penv/bin/platformio device list
~/.platformio/penv/bin/platformio run -t upload --upload-port /dev/ttyACM0
~/.platformio/penv/bin/platformio device monitor --port /dev/ttyACM0 --baud 115200
```

Không cần `uploadfs`. Để ngắt nguồn công suất motor trong lần thử Wi-Fi/IMU đầu. Dự kiến có log `[WIFI][INFO] LAN connected, ESP32 IP=...`, `[SERVER][INFO] Backend synchronized by STOP handshake`. Dashboard `http://192.168.1.19:8000/` sẽ báo online sau polling; IMU vẫn có thể unavailable độc lập. HTTP 401: token lệch; 403: kiểm tra subnet/LAN guard; 409 telemetry: session hoặc sequence; lỗi âm: kết nối/timeout. Nếu máy mới có client isolation/firewall, kiểm tra đường ESP32→Ubuntu mà không vô hiệu hóa toàn bộ firewall.

## Luồng và an toàn

- `wifi_client`: STA, sự kiện mất IP/disconnect lập tức hủy generation và yêu cầu STOP; reconnect không có vòng chờ kết nối.
- `device_client`: task riêng priority 2, GET `/api/device/command` mỗi khoảng 50 ms; POST `/api/device/telemetry` mỗi khoảng 100 ms làm heartbeat dữ liệu. Có bearer auth, timeout kết nối/đọc 100 ms, kiểm tra budget tổng 200 ms sau response, giới hạn body và không theo redirect. Không có HTTP server/frontend/filesystem trên ESP32.
- Task motor priority 4, tick 5 ms, không Serial/HTTP/I²C. Chỉ task này ghi motor sau setup. Snapshot telemetry được sao chép trong critical section ngắn.
- `command_lease` xác minh STOP handshake, server ID/epoch, sequence, hướng và speed, TTL tối đa 400 ms. Deadline tính từ **lúc bắt đầu request**, không từ lúc nhận response. Response trễ/hết TTL bị loại; cùng sequence không gia hạn deadline dù tiếp tục poll.
- Khi HTTP/Wi-Fi lỗi, lỗi JSON hoặc telemetry bị từ chối: clear lệnh, tăng generation, làm session UUID mới và STOP handshake lại. Generation chặn response cũ hoàn thành sau reconnect. Backend xóa lệnh cũ; browser phải thả/nhấn lại. Không lấy HTTP 200 làm heartbeat của người giữ nút.
- Motor còn kiểm tra ready/generation/deadline ở từng tick. TTL tối đa 400 ms + nhịp kiểm tra 5 ms được thiết kế dưới 500 ms; **chưa đo timing thật**. STOP là coast, không bảo đảm dừng cơ học ngay; EN cần kéo xuống phù hợp trong reset/bootloader.
- Giữ nguyên physical order FL/FR/RL/RR và mapping L298N #1=FR/RR. Dấu dịch ngang giữ nguyên; xoay trái `− + − +`, xoay phải `+ − + −`. `invertDirection` vẫn nằm trong cấu hình từng bánh. Không triển khai encoder/ROS 2.

IMU chạy riêng trong Arduino loop. Telemetry dùng số đo thật; mất/đọc lỗi/quá hạn trả các trục null. Timestamp là millis ESP32, backend cộng tuổi cache; firmware dự phòng thêm 200 ms budget HTTP vào tuổi mẫu để tránh mẫu trễ được xem như mới. Vì dự phòng bảo thủ, dữ liệu có thể bị đánh dấu stale sớm. Encoder chưa hoạt động nên `encoder_valid=false`, `rpm=null`, không suy RPM từ PWM.

## IMU: kết quả đối chiếu và giới hạn

Không có Git history truy cập được trong workspace (`git log -- src/main.cpp` báo không phải Git repository), nên không xác minh được commit từng chạy. Đối chiếu mã trước khi tách: `Wire.begin(SDA16,SCL17)` trước SparkFun `begin(Wire, address==0x69)`, bus 100 kHz và hai địa chỉ 0x68/0x69 được giữ nguyên. Pin motor 4–15 không trùng SDA16/SCL17; có static_assert chống trùng chân hoạt động. Không đổi GPIO hoặc điện áp.

`ImuDriver::begin()` khởi tạo bus, chờ ổn định 100 ms, scan ACK 0x08–0x77 một lần. Sau đó dò 0x68 rồi 0x69, SparkFun begin và đọc WHO_AM_I (mong đợi 0xEA); không áp dụng fallback/reset cho thiết bị có ID không đúng. Lỗi startup được in tên trạng thái. Nếu từ kế thất bại nhưng sáu trục còn hoạt động, giữ dữ liệu sáu trục thật và từ trường null. Mất IMU không chặn mạng/motor STOP.

Retry IMU mỗi 2 s, log lỗi dò/bus giới hạn 10 s; lỗi đọc được ghi ở thời điểm mất trạng thái. Nếu không thấy ACK, kiểm tra nguồn breakout/mass/dây/pull-up/CS/AD0 theo [sơ đồ gốc](../DynamuhSim_Tang1_SoDoNoiChan.md), ngắt nguồn trước khi thay dây. Không tự kéo I²C lên 5 V hoặc đổi mức logic. Nếu có ACK nhưng WHO_AM_I sai, xác minh model; nếu ID đúng nhưng begin lỗi, dùng trạng thái SparkFun để phân biệt khởi tạo/từ kế. **Chưa xác định nguyên nhân IMU mất kết nối hoặc xác nhận sửa xong trên phần cứng**, vì chưa có log scan/WHO_AM_I từ robot.

## Kiểm thử mô phỏng

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest server/tests -q
```

Test chỉ dùng TestClient/fixture, không gọi IP 192.168.1.19 và không tạo lệnh cho robot. Có native g++ C++17 test dùng chính `command_lease.cpp`: kinematics, PWM, STOP handshake, replay, duplicate không gia hạn, RTT, hết hạn, wrap millis, Wi-Fi/HTTP not-ready, generation cũ và disarm. Test Python đưa command thật do FastAPI giả lập trả vào policy C++; IMU offline vẫn cho device online, dữ liệu cache hết hạn thành null. Fixture dữ liệu không nằm trong telemetry firmware thực tế. Cần `g++` và requirements-dev để chạy đủ bộ.

Nguồn đối chiếu API thư viện: [Espressif HTTPClient](https://github.com/espressif/arduino-esp32/blob/master/libraries/HTTPClient/src/HTTPClient.h), [SparkFun ICM-20948](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary/blob/v1.3.2/src/ICM_20948.h). Build/test giả lập không xác minh được RF, mất server thật, tín hiệu I²C, dòng/điện áp, chiều bánh hoặc thời gian ngắt PWM thật.

Kết quả tại bàn giao: PlatformIO SUCCESS, RAM 39.184/327.680 byte (12,0%), flash 694.617/3.342.336 byte (20,8%); pytest 30 PASS, một cảnh báo deprecation Starlette/AnyIO trong TestClient. Test chạy bằng venv/cache tạm, không thay môi trường ROS 2. Chưa upload firmware, chưa gọi backend 192.168.1.19 hoặc điều khiển motor/đọc phần cứng thật.
