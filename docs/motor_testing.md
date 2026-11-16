> **Lưu ý phiên bản:** Test MotorDriver trên máy tính vẫn áp dụng. Phần thử bằng AP/curl là hướng dẫn cho firmware cũ; firmware Ubuntu Phase 2 chưa có command ingress. Chờ Phase 3/4 trước khi thử motor qua mạng. Xem [kiến trúc hiện tại](architecture.md).

# Kiểm thử MotorDriver — giai đoạn 2

## Phạm vi đã triển khai

`Drivers::MotorDriver` quản lý một kênh L298N, không phụ thuộc mạng/IMU. Constructor chỉ lưu cấu hình, không truy cập GPIO. `begin()` trả `bool`, khởi tạo PWM ở 0; lỗi attach PWM không cho `setSpeed()` chạy. `setSpeed(int16_t)` giới hạn −255…255; `getCommandedSpeed()` trả tốc độ đặt có dấu theo chiều logic, không phải RPM hay tốc độ đo. `invertDirection` chỉ đổi chiều điện ở driver.

`stop()` là coast: EN=0, IN1=IN2=LOW, hủy mọi lệnh đảo chiều đang chờ. Khi đổi chiều đang chạy, driver đưa về coast ít nhất `MOTOR_REVERSE_DEADTIME_MS=5` ms rồi mới đổi chiều. `setSpeed()` gọi `update()`; nếu chỉ gửi lệnh một lần thì bên sở hữu phải gọi `update()` định kỳ để hoàn tất khoảng chờ. Task động cơ hiện tại gọi `setSpeed()` mỗi 5 ms nên đáp ứng điều kiện này. Không gọi driver từ HTTP callback hoặc từ nhiều task.

Watchdog 400 ms vẫn nằm trong task cũ ở `main.cpp`; việc tách RobotController thuộc giai đoạn 3. Khi task/PWM không khởi tạo được, API hiện có từ chối chạy. MotorDriver không tự dừng theo timeout riêng: bên sở hữu phải thực hiện watchdog. Sau `setup()`, task motor là nơi duy nhất ghi các kênh động cơ. Có log khởi tạo `[MOTOR][INFO/ERROR]`; logger nhiều cấp dùng chung chưa triển khai.

## Unit test trên máy tính

Từ thư mục project, dùng compiler C++17 trên máy tính, không cần thêm dependency:

```sh
g++ -std=c++17 -Wall -Wextra -Werror -pedantic \
  -Itest/motor_driver/fakes -Iinclude \
  test/motor_driver/test_motor_driver.cpp src/drivers/motor_driver.cpp \
  -o /tmp/dynamuhsim-motor-driver-test
/tmp/dynamuhsim-motor-driver-test
```

Test compile **cùng `motor_driver.cpp` dùng cho firmware**, thay Arduino GPIO/PWM/millis bằng fake chỉ trong binary test. Fake không được đưa vào firmware. Test xác minh:

- Mapping FL/FR/RL/RR so với bảng chân yêu cầu; hai dấu đảo chiều cho cả bốn bánh.
- Không ghi GPIO trước begin; begin và begin lại đều dừng.
- Giới hạn PWM với đầu vào cực đại/cực tiểu `int16_t`.
- PWM về 0 trước khi đổi IN1/IN2; không xuất duty >255.
- Khoảng chờ đổi chiều, đổi mục tiêu trong khoảng chờ, STOP và speed=0 hủy mục tiêu cũ.
- Khoảng chờ vẫn đúng khi `millis()` tràn.
- Attach PWM thất bại giữ dừng, có thể thử begin lại.
- Chạy riêng FR không thay đổi các kênh FL/RL/RR.

Đã chạy test trên máy tính: PASS. Đã build firmware sau riêng giai đoạn 1 và sau giai đoạn 2: SUCCESS. Build cuối dùng RAM 48.480/327.680 byte, flash 1.144.108/3.342.336 byte. Build thực hiện với cache tạm `PLATFORMIO_CORE_DIR=/tmp/dynamuhsim-pio` để tránh tranh chấp cache có sẵn; đây không phải cấu hình project cần mang sang máy khác.

Test này không xác minh timing thật của LEDC/FreeRTOS, điện áp, dòng, nhiễu, Wi-Fi, chiều motor hoặc kết nối vật lý. Unit test Mecanum/chuẩn hóa vector sẽ được bổ sung khi triển khai giai đoạn 3.

## Thử từng bánh trên robot — chưa thực hiện

Nguồn phần cứng: [sơ đồ chân hiện có](../DynamuhSim_Tang1_SoDoNoiChan.md). Trước khi cấp nguồn, xác minh cấu hình/điện áp hộp pin, nguồn điều áp và dòng tải, mass chung, jumper nguồn logic L298N. Tháo ENA/ENB jumper, xác minh kéo xuống EN khi reset/bootloader; phần mềm không điều khiển chân trước khi CPU chạy. Xác minh mức logic IMU/encoder và model ESP32-S3; không coi GPIO35–38 là chân rảnh. Encoder đang tắt, các chân chưa gán và số đếm/vòng=0, không tự nối theo giả định.

1. Ngắt nguồn motor, kê robot chắc để cả bốn bánh không chạm đất, chuẩn bị công tắc ngắt nguồn motor độc lập. Kiểm tra dây theo bảng dưới.
2. Đặt `WHEEL_TEST_ENABLED=true` trong `include/config/settings.h`, build/nạp firmware. Không có test tự chạy lúc bật nguồn. Xem lệnh nạp và Wi-Fi trong [hướng dẫn firmware](../HUONG_DAN_FIRMWARE.md).
3. Gửi một xung 10% cho **FR**, rồi STOP bằng API đang có:

   ```sh
   curl --max-time 1 http://192.168.4.1/api/move -H 'Content-Type: application/json' -d '{"direction":"forward","speed":10,"wheel":"FR"}'
   curl --max-time 1 http://192.168.4.1/api/move -H 'Content-Type: application/json' -d '{"direction":"stop","speed":0}'
   ```

   Xung đơn tự hết hạn theo watchdog khoảng 400 ms nếu không có lệnh tiếp. Chế độ wheel test giới hạn tối đa 25%, không tăng PWM tùy tiện khi bánh không quay hoặc bị kẹt.
4. Thử lần lượt **FR → RR → FL → RL**, thay `wheel` tương ứng. Xác nhận chỉ đúng bánh được chọn quay; thử `backward` riêng từng bánh. Nếu ngược chiều lăn về trước, ngắt nguồn motor rồi đặt `invertDirection=true` ở đúng phần tử `MOTOR_CONFIGS` và build/nạp lại. Nếu quay sai bánh thì xác minh mapping/dây, không sửa dấu để che lỗi vị trí.
5. Thử lệnh đơn không gửi STOP, đo PWM về 0 trong tối đa 500 ms bằng thiết bị đo. Kiểm tra EN khi bật/reset/bootloader, STOP trong lúc đảo chiều và mất Wi-Fi. Thời gian này là ngắt điện điều khiển, không phải thời gian robot dừng cơ học.
6. Sau kiểm tra, đặt lại `WHEEL_TEST_ENABLED=false` và nạp lại. Ghi kết quả đo thật vào nhật ký; các ô dưới hiện **chưa kiểm tra**.

| Thứ tự | Bánh | Driver | PWM / IN1 / IN2 | Đúng vị trí/chiều/tự dừng |
|---|---|---|---|---|
| 1 | FR | #1 A | 12 / 4 / 5 | Chưa kiểm tra |
| 2 | RR | #1 B | 13 / 6 / 7 | Chưa kiểm tra |
| 3 | FL | #2 A | 14 / 8 / 9 | Chưa kiểm tra |
| 4 | RL | #2 B | 15 / 10 / 11 | Chưa kiểm tra |
