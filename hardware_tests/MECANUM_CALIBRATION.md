# Hiệu chỉnh chiều Mecanum

## Kết quả truy mapping

Nút Tiến/Lùi → FORWARD/BACKWARD. Nút Trái/Phải và A/D hoặc ←/→ →
STRAFE_LEFT/STRAFE_RIGHT. Q/E và hai nút Xoay → ROTATE_LEFT/ROTATE_RIGHT.
Frontend gửi direction + speed; backend giữ ý định, không phối bánh.
ESP32 parseMotion → CommandLease → wheelSpeeds → motor task gọi setSpeed
cho chỉ số FL/FR/RL/RR. Không có lớp RobotController riêng trong bản hiện tại.

Mixer tại `src/communication/command_lease.cpp`, bảng MOTION_SIGNS là nguồn
phối bánh duy nhất. API hiện chỉ có lệnh rời rạc và phần trăm PWM; không thêm
vx/vy/wz hoặc lệnh chéo. Đã đối chiếu: bảng dấu cũ đã đúng với bảng yêu cầu,
không thấy lỗi đổi thứ tự, nhầm dịch/xoay hoặc invert hai lần. Chưa chứng minh
nguyên nhân robot sai hướng là code mixer hay lắp bánh/chiều điện thực tế.

Theo thân robot, với cấu hình X **chưa được xác nhận trên robot này**:

| Lệnh | FL | FR | RL | RR |
|---|---:|---:|---:|---:|
| FORWARD | + | + | + | + |
| BACKWARD | − | − | − | − |
| STRAFE_LEFT | − | + | + | − |
| STRAFE_RIGHT | + | − | − | + |
| ROTATE_LEFT | − | + | − | + |
| ROTATE_RIGHT | + | − | + | − |
| STOP | 0 | 0 | 0 | 0 |

Đây là dấu LOGIC trước invert, không phải mức IN1/IN2 chung cho cả bốn motor.
Scale vẫn floor(percent × 255 / 100), ví dụ 25%=63. Hàm normalizeWheelSpeeds
chia cả vector theo cùng đỉnh khi vượt 255, dùng trung gian int64 tránh tràn;
sai số tỷ lệ do lượng tử hóa dưới 1 đơn vị PWM. Trong sáu lệnh rời rạc hiện tại,
đầu ra vốn đã nằm trong giới hạn nên không thay đổi duty/hướng cũ.

## Xác định từng bánh và chiều +

Giữ nguồn motor phù hợp, GND chung, kê bánh khỏi đất và có công tắc ngắt nguồn.
Dùng bài test riêng `motor-sequence`, không gửi CAL vào firmware web chính:

```sh
~/.platformio/penv/bin/pio device list
~/.platformio/penv/bin/pio run -e motor-sequence -j 1 -t upload
~/.platformio/penv/bin/pio device monitor -e motor-sequence --baud 115200
```

Lệnh trên dành cho người vận hành tự chạy. Chỉ nối một ESP32 để tự dò cổng;
nếu nhiều cổng, dùng --upload-port/--port với đúng thiết bị từ device list.
Thoát monitor cũ bằng Ctrl+C trước khi upload.

Gửi lần lượt, mỗi lệnh một dòng, chờ dừng hoàn toàn rồi gửi lệnh tiếp:

```text
CAL FL
CAL FR
CAL RL
CAL RR
```

Mỗi lệnh chỉ chạy bánh được chọn theo chiều logic + ở 35% trong 500 ms rồi
STOP, không tự lặp. CAL_PERCENT/CAL_MS ở đầu motor_sequence.cpp dễ chỉnh;
35% là điểm xuất phát từ mức SLOW đã dùng, không bảo đảm mọi motor khởi động
được từ đứng yên. STOP hoặc ! hủy ngay; CAL/START khi bận bị bỏ, không xếp hàng.
Trong ENCODER, CAL bị khóa; gửi MOTOR rồi gửi CAL mới trong lần nhập riêng.
START vẫn giữ nguyên chuỗi FR → RR → FL → RL với năm pha như trước.

Ví dụ log (invert/applied phụ thuộc cấu hình thực tế):

```text
CAL wheel=FL EN=14 IN1=8 IN2=9 logical_sign=+1 invert=true duty=35% PWM=89 applied=-89 duration_ms=500
CAL COMPLETE; all PWM=0; fresh CAL/START required
```

Quan sát tên bánh có đúng vị trí vật lý không: FL trước trái EN14 IN8/9;
FR trước phải EN12 IN4/5; RL sau trái EN15 IN10/11; RR sau phải EN13 IN6/7.
Quan sát chiều quay của vành chính: tại đỉnh bánh, chuyển động tiếp tuyến phải
hướng về đầu robot để tương ứng chiều lăn tiến. Không suy chiều từ dấu encoder.
Nếu sai chiều, đổi **boolean cuối** của đúng dòng trong
`include/config/settings.h`, mảng MOTOR_CONFIGS theo FL/FR/RL/RR.
Ví dụ chỉ FL sai: đổi dòng FL từ false sang true, không đổi GPIO hoặc dấu mixer.
Cấu hình này dùng chung test/main; MotorDriver áp dụng invert đúng một lần.
Theo quan sát mới của người vận hành: FL/RL invert=true, FR/RR invert=false;
logic tiến ++++ tương ứng điện -+-+. Chiều điện + là IN1=HIGH, IN2=LOW;
chiều điện - là IN1=LOW, IN2=HIGH. Không suy dấu từ góc nhìn trục ngoài.
Encoder polarity phải hiệu chỉnh riêng; lượt này không sửa encoder.

Tiếp theo xác nhận hướng con lăn ở cả bốn bánh tạo cấu hình X theo góc nhìn
trên xuống. Nếu chưa rõ, cần ảnh nhìn từ trên xuống thấy cả bốn bánh và đánh dấu
đầu robot trước khi kết luận bảng dấu phù hợp robot. Không sửa GPIO để bù bánh
lắp sai vị trí/hướng con lăn.

## Trở về firmware web chính

Thoát monitor và nạp lại environment chính sau khi sửa đúng invert:

```sh
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1 -t upload
```

Kê bánh kiểm tra STOP, tiến, thả, lùi, dịch, xoay. Sau đó mới đặt xuống sàn và
thử tốc độ thấp từng hướng trong thời gian ngắn. Trái/phải luôn theo thân robot.
Boot/nhả nút/pointercancel/mất focus/tab ẩn/mất mạng/hết TTL vẫn STOP; không
thay HTTP/session/watchdog hoặc tự phát lại MOVE. Cùng PWM chưa bảo đảm cùng
RPM, chưa thêm PID hoặc thông số hộp số/PPR.

## Thay đổi và kiểm chứng

Sửa command_lease.cpp/.h cho bảng dấu và chuẩn hóa; settings.h thêm kiểm tra
thứ tự config, GPIO giữ nguyên; lượt hiệu chỉnh tiếp theo đổi FL/RL invert=true theo quan sát thực tế. motor_sequence.cpp thêm CAL;
firmware_policy.cpp, motor_pipeline.cpp và host/test_motor_sequence.cpp bổ sung
test. Không sửa UI/backend, main.cpp, MotorDriver hoặc các bảo vệ điều khiển.

10 test API/policy/driver PASS (3,42 s), frontend Node PASS. Host chạy sketch thật
với GPIO/Serial giả lập: chuỗi motor cũ và CAL đều PASS ở cả hai cấu hình encoder
bật/tắt; kiểm tra riêng từng lần ghi chỉ tối đa một motor có duty khác 0.
Test invert bao phủ cả 16 tổ hợp, hai chiều và đúng GPIO vật lý; test chuẩn hóa
bao phủ vector trong/vượt giới hạn, zero và int32 cực trị.
Chưa upload, chạy motor, Serial Monitor hoặc server; host test không xác minh
được chiều tiến, kiểu lắp X, lực kéo và tốc độ thực trên robot.

Git diff không khả dụng vì workspace hiện không có Git repository. Đã lưu bản
trước sửa tại /tmp/dynamuhsim-mecanum-before, giữ nguyên các thay đổi lượt trước.

Build firmware chính đúng một lần: SUCCESS, esp32-s3-devkitc-1, 22,72 giây;
RAM 48.680 byte (14,9%), flash 1.141.556 byte (34,2%).

## Cập nhật theo quan sát chiều điện của người vận hành

Đã đổi FL/RL invert=true, FR/RR invert=false trong settings.h. Không đổi mixer.
MotorDriver: điện + → IN1=HIGH/IN2=LOW; điện - → IN1=LOW/IN2=HIGH;
STOP → PWM=0 và cả hai IN=LOW. Không định nghĩa dấu bằng chiều trục nhìn ngoài.

| Lệnh | Logic FL/FR/RL/RR | Điện FL/FR/RL/RR |
|---|---|---|
| FORWARD | ++++ | -+-+ |
| BACKWARD | ---- | +-+- |
| STRAFE_LEFT | -++- | ++-- |
| STRAFE_RIGHT | +--+ | --++ |
| ROTATE_LEFT | -+-+ | ++++ |
| ROTATE_RIGHT | +-+- | ---- |
| STOP | 0000 | 0000 |

Host test đi qua mixer và MotorDriver thật ở PWM 40%=102 kiểm tra riêng mục
tiêu logic, PWM điện có dấu, duty EN và mức IN1/IN2 ở cả 7 hàng: PASS.
Test policy gồm bảng logic, chuẩn hóa, TTL, STOP/reconnect và rollover: PASS.
Cấu hình X của con lăn và kết quả chạy trên sàn vẫn cần xác minh thực tế.
