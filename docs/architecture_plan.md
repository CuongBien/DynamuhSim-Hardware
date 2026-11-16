> **Kế hoạch chuyển modular trước đây.** Trạng thái và kế hoạch Ubuntu gateway mới nhất nằm trong [architecture.md](architecture.md). Chưa triển khai thêm các module còn lại trong bảng lịch sử này.

# Kế hoạch Modular Layered Architecture

Phạm vi lượt đầu: chỉ giai đoạn 1–2. Firmware web/IMU/watchdog hiện có được giữ hoạt động trong thời gian chuyển đổi; chưa gọi đó là kiến trúc modular hoàn chỉnh. Không tạo module rỗng để biểu thị tính năng đã hoàn thành.

| Giai đoạn | File tạo/sửa | Công việc |
|---|---|---|
| 1 | `include/config/pins.h`, `include/config/settings.h`, `include/core/types.h`, `include/RobotConfig.h`, `platformio.ini` | Mapping, tham số, kiểu chung, C++17; build trước bước 2 |
| 2 | `include/drivers/motor_driver.h`, `src/drivers/motor_driver.cpp`, `src/main.cpp`, `test/motor_driver/`, hướng dẫn motor | Tách HAL một kênh, tích hợp bốn bánh vào task cũ, kiểm thử GPIO/PWM mô phỏng và build |
| 3 — chưa làm | `include/control/{mecanum,robot_controller}.h`, `src/control/{mecanum,robot_controller}.cpp`, `include/core/logger.h`, `src/core/logger.cpp`, unit tests kinematics | Tách điều phối/watchdog, state machine, xoay, chuẩn hóa PWM, logging theo module |
| 4 — chưa làm | `include/drivers/imu_driver.h`, `src/drivers/imu_driver.cpp` | Tách IMU, timestamp/validity; giữ web và motor độc lập |
| 5 — chờ xác minh | `include/drivers/encoder.h`, `src/drivers/encoder.cpp` | Chỉ triển khai khi chốt board/pin, tín hiệu, số đếm mỗi vòng bánh; hiện tắt cấu hình |
| 6 — chưa làm | `include/network/{wifi_manager,web_server}.h`, `src/network/{wifi_manager,web_server}.cpp`, `docs/api.md` | Tách mạng/API; bổ sung `/api/stop`, `/api/motors`, `/api/health` và schema |
| 7 — chưa làm | `data/index.html` và CSS/JS nếu cần | Xoay trái/phải, telemetry từng bánh, RPM thật khi encoder sẵn sàng, trạng thái hệ thống |
| 8 — chưa làm | `README.md`, `docs/{hardware_wiring,debugging,api}.md`, kiểm thử tích hợp | Hoàn thiện tài liệu và kiểm chứng toàn hệ thống |

`Motion` và `RobotState` ở giai đoạn 1 chỉ định nghĩa kiểu cho các bước sau. Chúng chưa thêm lệnh xoay hoặc state machine vào HTTP API hiện có. `DEBUG_ENABLED` cũng chỉ là tham số chuẩn bị cho logger, chưa thay thế Serial hiện tại.

Hướng phụ thuộc dự kiến: config/core → drivers → control; network gọi control và đọc snapshot telemetry; `main.cpp` làm composition root. Driver motor không biết Wi-Fi, HTTP hoặc IMU. Chỉ task động cơ sở hữu các driver sau setup; HTTP gửi lệnh qua cơ chế đồng bộ hiện có.
