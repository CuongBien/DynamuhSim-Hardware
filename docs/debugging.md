> Cập nhật Phase 3: xem [cấu hình STA, telemetry và IMU](phase3.md). Motor output mặc định disarmed, file mạng riêng cần được điền; các ghi chú Phase 2 bên dưới là lịch sử chuyển kiến trúc.

# Debugging Ubuntu gateway — mốc Phase 2

| Nhóm | Triệu chứng | Kiểm tra |
|---|---|---|
| SERVER | Không khởi động | Dùng factory `server.main:create_app`, chạy từ project root; token environment >=32 ký tự, dependency từ requirements. Không log hoặc đưa token vào URL |
| SERVER | HTTP 403 | Client thuộc trusted subnet; không dùng Origin khác host/port; giữ `--no-proxy-headers`, không giả X-Forwarded-For để vượt LAN guard |
| SERVER | HTTP 401 | Device API cần bearer token trùng environment; token không nhập vào browser |
| SAFETY | HTTP 409 | Epoch đổi do STOP/timeout/reconnect, sequence cũ, hold khác hoặc session sai. Thả nút và nhấn lại; không tự retry heartbeat cũ bằng epoch mới |
| WIFI | ESP32 offline | Đây là kết quả dự kiến của Phase 2: firmware chưa có STA client. Phase 3 mới dùng IP LAN Ubuntu/SERVER_HOST, cùng subnet, tránh AP isolation |
| IMU | Toàn null | Chưa có telemetry, mất thiết bị, mẫu invalid hoặc quá 300 ms. Không chèn số mẫu. Người dùng báo địa chỉ 0x68/từ kế hoạt động; vẫn phải kiểm tra dữ liệu thật sau tích hợp |
| MOTOR | PWM/RPM hiển thị — | Chưa có báo cáo thiết bị còn hạn. RPM luôn null khi encoder chưa xác minh; PWM trong dashboard là thiết bị báo về, không suy ra từ lệnh yêu cầu |
| MOTOR | Motor không chạy với firmware mới | Mốc Phase 2 chủ động không có command ingress; driver khởi tạo coast và task chỉ nhận STOP. Không dùng hướng dẫn AP/curl cũ để thử |
| WEB | Giữ nút bị ngắt | Backend không nhận heartbeat trong TTL hoặc WS mất dữ liệu. Kiểm tra lỗi console/network; giữ để chạy, Q/E xoay, Space/STOP dừng; reconnect không tự chạy lại |
| TEST | Pytest tải launch_testing/ROS hoặc thiếu yaml | Chạy với `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`; dùng venv riêng, không cài bổ sung vào ROS/system Python |

Log firmware còn `[MOTOR][INFO/ERROR]`, `[IMU][INFO/ERROR]` và `[WIFI][WARN]` báo thiếu client Phase 3. Backend có logger SERVER và SAFETY cho lifecycle/STOP/timeout. Không log từng vòng motor hoặc từng heartbeat. Logging kết nối Wi-Fi thật và đo watchdog toàn tuyến thuộc các phase sau.

Chẩn đoán IMU đã bổ sung trong `main.cpp`: mỗi lần dò thất bại ghi `probe_error` riêng 0x68/0x69, hoặc `I2C ACK` rồi trạng thái SparkFun begin, WHO_AM_I và lỗi fallback. Nếu cả hai địa chỉ không ACK, kiểm tra nguồn breakout đúng loại, GND, SDA16/SCL17, NCS/CS, AD0 và pull-up/chuyển mức theo sơ đồ module (ngắt nguồn trước khi đổi dây). Không tự kéo I²C lên 5 V. Nếu ACK nhưng WHO_AM_I khác 0xEA, cần xác minh đúng model cảm biến; nếu WHO_AM_I đúng mà begin thất bại, dùng chuỗi trạng thái để tách lỗi cấu hình/từ kế khỏi lỗi mất thiết bị. Các log này không chứng minh nguyên nhân phần cứng cho đến khi có kết quả thật từ ESP32.

Nguồn/pin: theo [sơ đồ gốc](../DynamuhSim_Tang1_SoDoNoiChan.md), chưa coi pin/nguồn 4 viên đã an toàn; xác minh cấu hình pin, nhánh điều áp/dòng tải, jumper L298N, mass chung, mức I²C/encoder. Giữ kéo xuống EN trong reset/bootloader. GPIO35–38, CPR/PPR và encoder vẫn chưa được xác minh.

Khi đến Phase 4, kê cao cả bốn bánh, kiểm tra mapping FR→RR→FL→RL, dấu bánh, con lăn, từng chiều và STOP. Đo EN về 0 tối đa 500 ms khi tắt Wi-Fi, tắt server, hết TTL và cố tình làm HTTP chậm. Ngắt PWM là coast, không đồng nghĩa dừng cơ học ngay. Không xác nhận an toàn điện/timing chỉ từ build hoặc test mô phỏng.
