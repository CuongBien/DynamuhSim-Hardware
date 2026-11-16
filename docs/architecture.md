> Phase 3 đã có STA client, polling/telemetry, generation/TTL guard và IMUDriver. Xem [bàn giao Phase 3](phase3.md); nội dung Phase 1/2 dưới đây giữ để đối chiếu lịch sử.

# Ubuntu gateway — Phase 1: phân tích và kế hoạch

## Hiện trạng đã đọc

- PlatformIO ESP32-S3, Arduino/C++17; HAL MotorDriver đã tách và có test.
- `main.cpp` đang chứa AP, HTTP, LittleFS, lệnh Mecanum, watchdog task riêng và đọc SparkFun IMU. Chưa có MecanumController/IMUDriver độc lập để giữ nguyên như các module; giữ phần motor và thuật toán IMU hiện có.
- GPIO khớp [sơ đồ nguồn](../DynamuhSim_Tang1_SoDoNoiChan.md): FR 12/4/5, RR 13/6/7, FL 14/8/9, RL 15/10/11; I²C 16/17. Người dùng xác nhận IMU thực tế 0x68 và từ kế khởi tạo được; tác nhân chưa tự kiểm tra thiết bị.
- Encoder chưa xác minh chân, mức logic và số đếm/vòng, tiếp tục tắt. Không sửa MotorDriver hoặc dấu bánh.

## Các phase

1. Phân tích này và đề xuất file.
2. Tạo `server/{main,config}.py`, `server/api/{routes,websocket}.py`, `server/services/{robot_service,telemetry_service}.py`, `server/models/schemas.py`, requirements và test. Chuyển `data/index.html` thành `server/static/{index.html,style.css,app.js}`. Gỡ AP/HTTP/LittleFS khỏi `src/main.cpp`, mật khẩu khỏi settings và filesystem khỏi PlatformIO. Firmware chuyển sang trạng thái chờ an toàn, chưa có đường nhận lệnh.
3. Chưa triển khai: `include/communication/wifi_client.h`, `src/communication/wifi_client.cpp`, cấu hình Wi-Fi riêng bị ignore, STA reconnect, polling và telemetry; chuyển nguyên thuật toán Mecanum/IMU sang module tương ứng khi cần. Thêm unit test xoay/kinematics tại bước này.
4. Chưa triển khai: tích hợp với ESP32 thật, đo watchdog/mất mạng/server, xác minh UI toàn tuyến.
5. Chưa hoàn thiện: tài liệu vận hành cuối cùng. Hướng dẫn Phase 2 nằm trong `server/README.md`, lỗi hiện biết trong `docs/debugging.md`.

## Kiến trúc đích

Browser HTTP/WS → FastAPI Ubuntu → ESP32 chủ động GET command/POST telemetry qua LAN → task motor và IMU. ESP32 không phục vụ HTTP/frontend. FastAPI không biết GPIO và không tạo số đo hoặc RPM giả. UI hiển thị PWM thực tế được thiết bị báo về, tách khỏi lệnh đang yêu cầu.

Trong Phase 2, chỉ frontend/backend và giao thức được thử bằng client mô phỏng. ESP32 chưa kết nối backend, UI thật sẽ báo offline. Không dùng `uploadfs` nữa; không upload firmware trong công việc này.

## Giao thức và ranh giới an toàn

- Backend giữ lệnh trong RAM của **một process**, bắt đầu STOP mỗi lần khởi động. Chạy Uvicorn `--workers 1`; không dùng reload lúc vận hành.
- Trình duyệt gửi heartbeat 100 ms khi giữ; TTL lệnh 300 ms, thiết bị polling không gia hạn TTL. Server dùng monotonic clock. Phản hồi có server ID, sequence, control epoch và TTL còn lại.
- STOP, hết TTL, device offline hoặc device session mới làm mất hiệu lực epoch cũ. Heartbeat đến muộn bị từ chối. Browser phải thả và nhấn lại, không tự lấy epoch mới để tiếp tục lệnh cũ.
- Mỗi lần ESP32 boot/reconnect tạo `device_session` UUID mới; lần GET đầu trả STOP, xóa lệnh cũ. POST telemetry chỉ chấp nhận session đang dùng. Đây là hợp đồng Phase 3, chưa có client firmware.
- Firmware tương lai phải tính hạn địa phương từ **thời điểm bắt đầu request** cộng TTL còn lại, trừ thời gian request; kiểm tra sequence/server/session, loại phản hồi trễ, ngắt ngay khi lỗi HTTP/Wi-Fi và watchdog cứng tối đa 500 ms trong task motor. Không dùng TTL mới để kéo dài một sequence cũ.
- API thiết bị dùng bearer token lấy từ environment, không có token mặc định. HTTP và WS giới hạn địa chỉ client theo danh sách LAN tin cậy; browser dùng same-origin, không bật CORS, mutation từ origin khác bị chặn. HTTP thường chỉ dùng LAN tin cậy, không mở port forwarding.

Nguồn tham khảo framework: [FastAPI WebSocket tests](https://fastapi.tiangolo.com/advanced/testing-websockets/), [FastAPI static files](https://fastapi.tiangolo.com/tutorial/static-files/).

## Kết quả Phase 2 thực tế

- Backend/frontend đã tạo theo các file liệt kê ở Phase 2; đủ 8 HTTP endpoint và WS telemetry, schema Pydantic cho request/response, token/LAN guard, command lease/sequence/epoch. Frontend chuyển hoàn toàn sang `server/static`, không còn HTML trong `data`.
- Firmware đã gỡ AP/WebServer/LittleFS/ArduinoJson và mật khẩu AP khỏi source; không đổi `config/pins.h`, MotorDriver hoặc cấu hình dấu bánh. Thuật toán đọc IMU và task watchdog hiện có được giữ. Chưa có command ingress nên motor luôn được yêu cầu dừng.
- `pio run`: SUCCESS, RAM 23.984/327.680 byte, flash 389.981/3.342.336 byte. Cache build tạm `/tmp/dynamuhsim-pio`, không phải yêu cầu cấu hình triển khai.
- Test API: 27 PASS, dùng TestClient/thiết bị giả và clock kiểm soát để kiểm tra TTL, validation, auth, reconnect/restart và telemetry stale. Có một cảnh báo deprecation từ tương tác Starlette/AnyIO trong TestClient, không có test thất bại.
- Test logic frontend bằng Node/DOM mock: PASS; kiểm tra cú pháp JS: PASS. Smoke test khởi động Uvicorn thật trên loopback, HTTP/static/TTL/WebSocket: PASS, đã tự dừng server. Unit test MotorDriver hiện có: PASS.
- Chưa thử giao diện bằng browser thật, chưa có STA/polling/telemetry ESP32, chưa có unit test Mecanum mới, chưa đo watchdog/mất mạng trên robot; không upload firmware. Các phần này thuộc Phase 3–5, không coi test giả lập là kiểm thử phần cứng.
