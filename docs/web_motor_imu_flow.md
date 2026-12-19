# Luồng điều khiển motor và dữ liệu IMU qua web

Ngày kiểm tra: 06/11/2026. Mốc source: `13025a4` (`working-web-motors-v1`).

Tài liệu mô tả code đang có sau khi quay lại phiên bản đã lưu. Đây là kiểm tra tĩnh source, không phải kết quả chạy trên ESP32. Lượt này chỉ thêm tài liệu, không sửa firmware/backend/frontend, không build, upload, chạy server hay motor. Không đọc hoặc đưa mật khẩu/token vào tài liệu.

## 1. Kiến trúc thực tế

ESP32 chạy Wi-Fi Station và chủ động kết nối Ubuntu qua HTTP. Ubuntu phục vụ giao diện web; trình duyệt không điều khiển trực tiếp ESP32. Host mặc định trong source là `192.168.1.19:8000`, có thể được cấu hình riêng ghi đè. IP ESP32 được cấp qua mạng LAN, không cố định trong code.

```text
Lệnh motor:
Nút/phím web → POST /api/move hoặc /api/stop → RobotService
  → ESP32 GET /api/device/command → CommandLease → mailbox motor
  → motorTask → bảng Mecanum → MotorDriver → L298N → motor

Vị trí chính xác của bảng Mecanum: CommandLease tính PWM trước khi ghi mailbox;
motorTask kiểm tra hạn lệnh rồi áp dụng PWM đã tính.

Dữ liệu hiển thị:
ICM-20948 → Wire → ImuDriver → snapshot trong RAM ESP32
  → POST /api/device/telemetry → TelemetryService trên Ubuntu
  → WebSocket /ws/telemetry → app.js → dashboard
```

Hai endpoint thiết bị yêu cầu `Authorization: Bearer <device token>`. Cấu hình riêng nằm trong `include/config/network_secrets.h` và `server/.env`; token hai bên phải khớp. Backend kiểm tra mạng LAN được phép và cùng origin cho điều khiển từ trình duyệt.

## 2. Từ giữ nút đến PWM

### Trình duyệt

Nguồn: `server/static/index.html`, `server/static/app.js`.

| Thao tác | Tên lệnh API |
|---|---|
| Tiến, ↑, W | `FORWARD` |
| Lùi, ↓, S | `BACKWARD` |
| Trái, ←, A | `STRAFE_LEFT` |
| Phải, →, D | `STRAFE_RIGHT` |
| Xoay trái, Q | `ROTATE_LEFT` |
| Xoay phải, E | `ROTATE_RIGHT` |
| DỪNG, Space | `STOP` |

- Khi bắt đầu giữ, web tạo `hold_id` mới, lấy `control_epoch` hiện có và gửi MOVE ngay.
- Trong lúc giữ, gửi heartbeat MOVE mỗi **100 ms**. Mỗi heartbeat tăng `client_seq` và dùng mức slider hiện tại.
- Slider hiện có: **10–60%**, bước 5%, mặc định 25%. Schema API cho phép 0–100%.
- Chỉ một request điều khiển đang xử lý; heartbeat mới thay heartbeat đang chờ, STOP được ưu tiên trước heartbeat chờ. STOP vẫn phải đợi request đang xử lý hoàn tất hoặc timeout.
- Timeout fetch phía web là **250 ms**. Lỗi request xóa trạng thái giữ, đánh dấu mất kết nối và yêu cầu STOP.
- Thả nút/phím, `pointercancel`, mất pointer capture, mất focus, tab ẩn hoặc rời trang đều có đường gửi STOP. Rời trang dùng fetch `keepalive` nhưng không bảo đảm gói tin đến nơi; TTL bảo vệ khi gói bị mất.
- Web chỉ bắt đầu giữ khi thiết bị online, có epoch, không còn request/STOP đang xử lý và tab đang hiển thị. Sau lỗi phải thả và nhấn lại.

Body `POST /api/move` gồm `direction`, `speed`, `control_epoch`, `hold_id`, `client_seq`. `POST /api/stop` hiện không cần body.

### Backend giữ lệnh có thời hạn

Nguồn: `server/api/routes.py`, `server/services/robot_service.py`, `server/models/schemas.py`, `server/config.py`.

Backend chỉ nhận MOVE khi thiết bị còn online và kênh polling còn mới. Nó kiểm tra epoch, quyền sở hữu hold và thứ tự `client_seq`; không chấp nhận heartbeat cũ/trùng để gia hạn.

Heartbeat MOVE hợp lệ tăng `seq` lệnh và đặt deadline mới, mặc định **300 ms** từ thời điểm backend nhận. ESP32 GET lệnh chỉ đọc thời gian còn lại, **không gia hạn deadline của người điều khiển**. Phản hồi lệnh gồm:

```text
server_id, control_epoch, seq, direction, speed, valid_for_ms
```

STOP đặt hướng STOP, speed=0, TTL=0, tăng seq và đổi epoch để vô hiệu hóa hold cũ. Lý do mặc định của `/api/stop` là `Browser STOP`; chuỗi này không chỉ ra cụ thể sự kiện nút/phím/focus nào đã gửi STOP.

Task backend gọi snapshot khoảng **25 ms/lần** để kiểm tra hết hạn; các thao tác move/poll/receive/snapshot cũng kiểm tra hạn.

### ESP32 nhận và áp dụng

Nguồn: `src/communication/device_client.cpp`, `src/communication/command_lease.cpp`, `src/main.cpp`.

ESP32 đặt lịch polling mỗi **75 ms**, telemetry mỗi **150 ms**. Đây là chu kỳ mục tiêu; HTTP chạy đồng bộ trong task mạng nên request chậm làm chu kỳ thực tế dài hơn. Poll được xét trước telemetry trong mỗi lần update, hai request dùng chung một client/socket và chạy tuần tự.

`CommandLease` kiểm tra schema, UUID, hướng, speed, seq và TTL tối đa **400 ms**. Sau khi đồng bộ STOP, MOVE phải khớp server/epoch. Deadline local tính từ **lúc bắt đầu GET + TTL nhận được**, vì vậy trừ bảo thủ toàn bộ độ trễ khứ hồi. Request tới quá muộn bị từ chối; cùng seq không được kéo dài hạn cũ.

Lệnh được ghi vào mailbox có bảo vệ critical section. `motorTask` là nơi duy nhất ghi motor sau setup, chạy mục tiêu **5 ms/lần**, priority 4. Task mạng priority 2; đọc IMU nằm trong Arduino loop. Motor task không đợi Serial, HTTP hay I²C.

Motor chỉ nhận PWM khác 0 nếu: output được bật, backend/Wi-Fi sẵn sàng, generation của lệnh còn khớp và deadline chưa hết. Hiện `MOTOR_OUTPUT_ENABLED=true`; encoder không tham gia điều kiện này.

## 3. Bánh vật lý, mixer và đảo chiều

Nguồn: `include/config/pins.h`, `include/config/settings.h`, `src/communication/command_lease.cpp`, `src/drivers/motor_driver.cpp`.

| Bánh | EN/PWM | IN1 | IN2 | invert |
|---|---:|---:|---:|---|
| FL, trước trái | 14 | 8 | 9 | true |
| FR, trước phải | 12 | 4 | 5 | false |
| RL, sau trái | 15 | 10 | 11 | true |
| RR, sau phải | 13 | 6 | 7 | false |

L298N #1 điều khiển bên phải, #2 điều khiển bên trái. Trước/trái/phải tính theo thân robot. Bảng logic nằm duy nhất tại `MOTION_SIGNS`; dấu điện được đảo đúng một lần trong driver.

| Lệnh | Logic FL FR RL RR | Điện FL FR RL RR sau invert |
|---|---|---|
| FORWARD | + + + + | − + − + |
| BACKWARD | − − − − | + − + − |
| STRAFE_LEFT | − + + − | + + − − |
| STRAFE_RIGHT | + − − + | − − + + |
| ROTATE_LEFT | − + − + | + + + + |
| ROTATE_RIGHT | + − + − | − − − − |
| STOP | 0 0 0 0 | 0 0 0 0 |

Logic + là chiều lăn giúp robot tiến. Điện +: IN1=HIGH, IN2=LOW; điện −: IN1=LOW, IN2=HIGH. Không suy chiều lăn chỉ từ chiều trục quan sát bên ngoài.

PWM là `floor(percent × 255 / 100)`, tần số **1 kHz**, độ phân giải **8 bit**. Ví dụ 25% cho duty=63; tiến có PWM điện `−63,+63,−63,+63`. Hàm chuẩn hóa đồng thời bốn bánh giữ tỷ lệ nếu vượt ±255. Driver tắt EN trước khi đổi IN, có deadtime đảo chiều **5 ms**. STOP ghi PWM=0, IN1=IN2=LOW, cho bánh thả trôi; không phải phanh cơ khí tức thời.

Bảng giả định bánh Mecanum bố trí con lăn X phù hợp. Code không xác minh được cách lắp bánh thực tế. Cùng PWM không bảo đảm cùng RPM.

## 4. STOP, timeout và session

| Tình huống | Xử lý hiện tại |
|---|---|
| Boot | EN xuống LOW trước radio/I²C; khởi tạo driver ở STOP |
| Chưa đồng bộ backend | Không cho MOVE tác động motor |
| Thả nút | Web gửi STOP; TTL vẫn bảo vệ nếu STOP không đến |
| Không có heartbeat người giữ | Backend hết hạn mặc định 300 ms; ESP32 giữ deadline local tối đa 400 ms |
| Wi-Fi mất | Callback vô hiệu hóa backend, tăng generation, ghi yêu cầu STOP |
| GET command lỗi hoặc JSON/policy lỗi | Vô hiệu hóa backend và STOP, retry có backoff |
| POST telemetry lỗi hoặc ACK không hợp lệ | Cũng vô hiệu hóa backend và STOP |
| HTTP đang chờ | Motor task vẫn kiểm tra deadline độc lập |
| Kết nối phục hồi | GET có `require_stop=true`, backend xóa hold cũ; cần thả/nhấn mới |

Lỗi transport tạm thời **không tạo device_session mới**. Session được tạo khi client chưa có session; telemetry sequence tiếp tục tăng qua lỗi mạng. Recovery reset lease và đồng bộ STOP lại; polling ổn định không thêm `require_stop`.

HTTP connect timeout=300 ms, read timeout=500 ms, giới hạn phản hồi=1500 ms theo kiểm tra code; không nên hiểu các giá trị này là giới hạn cứng cho mọi lời gọi thư viện bên trong. Backoff lỗi backend tăng từ 250 lên tối đa 2000 ms bằng lịch millis; Wi-Fi yêu cầu reconnect mỗi 10 giây, không có vòng chờ kết nối.

Yêu cầu dừng dưới 500 ms được thiết kế bằng lease tối đa 400 ms và task motor 5 ms, độc lập HTTP. Độ trễ thật vẫn cần đo trên phần cứng; không thể chứng minh chỉ bằng source/build. HTTP 200 không chứng minh người dùng còn giữ nút, motor đã quay, hoặc IMU hợp lệ.

## 5. IMU được đọc thế nào

Nguồn: `src/drivers/imu_driver.cpp`, `include/config/settings.h`, `src/main.cpp`; dependency SparkFun ICM-20948 **1.3.2** theo `platformio.ini`.

1. Khởi tạo `Wire.begin(16,17,100000)`, timeout **20 ms**. Chỉ dò hai địa chỉ IMU. Nếu cả hai trả mã 2 và hai đường bus ban đầu ở mức cao, [thử đọc trực tiếp thanh ghi 0x00](microros_jetson.md#kiểm-tra-bản-sửa-e09-khi-thấy-probe22) và yêu cầu giá trị 0xEA trước khi chọn bank.
2. Probe 0x68 trước rồi 0x69. ACK chưa đủ: ghi bank select register 0x7F=0, đọc WHO_AM_I register 0x00 bằng repeated-start; yêu cầu giao dịch thành công, nhận một byte và ID=0xEA.
3. Gọi `imu.begin(Wire, address == 0x69)`: tham số thứ hai là bit AD0, không truyền nguyên địa chỉ.
4. Chờ settle 250 ms bằng millis. Đọc ID qua thư viện; nếu begin/ID hợp lệ thì dùng cấu hình mặc định. Nếu begin lỗi nhưng ID hợp lệ, thử cấu hình accel/gyro sáu trục có kiểm tra kết quả, không reset lần hai, để từ kế lỗi không nhất thiết chặn accel/gyro.
5. Arduino loop gọi `imu.update()` mục tiêu mỗi **20 ms**. Chỉ `getAGMT()` khi `dataReady()`; chỉ cập nhật mẫu sau status OK và sáu giá trị hữu hạn.
6. Accel đổi từ mg sang m/s² bằng `mg × 9.80665 / 1000`; gyro giữ °/s. Không trừ trọng lực: cảm biến đứng yên thường có độ lớn gia tốc gần 9.81 m/s².
7. Từ kế có validity riêng: không công bố mẫu overflow; chỉ cập nhật khi cờ DRDY bật. Dữ liệu đưa ra API/web theo đơn vị µT của thư viện hiện được sử dụng.

Snapshot chứa connected, valid, hasSample, magValid, lastUpdate, lastMag và chín trục. Chưa có `sample_seq` hay trường chi tiết `read_status` trong schema phiên bản này.

### Cách xử lý lỗi và mẫu cuối hiện tại

- `dataReady=false` với status OK/NoData và tuổi dưới 300 ms: giữ mẫu trước đó, không đổi lastSample.
- Nếu không có mẫu mới đến 300 ms hoặc status lỗi khác: đặt initialized/valid/magValid=false, sau đó đi vào đường retry. Retry mục tiêu 2 giây tính theo lastProbe, không phải lúc phát sinh mọi lỗi.
- `getAGMT` lỗi: cũng hạ initialized/valid/magValid; không gửi trục như dữ liệu hợp lệ.
- Probe lỗi được hạn chế log khoảng 10 giây/lần. Các log lỗi đọc runtime không có cùng bộ hạn chế trực tiếp, dù việc hạ initialized chuyển chương trình sang retry.
- beginBus chỉ chạy lại khi busReady=false; không chủ động khởi tạo lại Wire ở mỗi lần probe.

Code hiện lấy `getWhoAmI()` rồi đọc `imu.status`; lượt kiểm tra này không đọc mã dependency nên chưa chứng minh trường status đó luôn phản ánh giao dịch ID vừa thực hiện. Cần đối chiếu implementation thư viện nếu chẩn đoán tiếp lỗi ID/Underflow. Không thể kết luận điện áp, dây hay IC hỏng từ source này.

## 6. Từ IMU lên dashboard và tuổi mẫu

`sendTelemetry()` lấy snapshot, gửi IP, uptime ESP32, robot state, error, stop_reason, imu và bốn motor. Backend xác thực, kiểm tra schema/session và telemetry_seq tăng; nhận thành công mới cập nhật cache/last_seen, trả `{"ok":true}`.

Tuổi IMU tại firmware được tính hiện tại như sau:

```text
age_gửi = (millis_lúc_tạo_telemetry − lastUpdate) + 200 ms
valid_gửi = connected AND valid AND hasSample AND age_gửi < 300 ms

age_web = age_gửi + thời_gian_cache_ở_Ubuntu
valid_web = valid_gửi AND age_web < 300 ms
```

**200 ms là phần dự phòng cố định**, không phải thời gian mạng đo được. Backend cộng thời gian đã giữ report kể từ lúc nhận, không so millis ESP32 với đồng hồ Ubuntu và không tự đo chính xác độ trễ từ lúc tạo JSON đến lúc Ubuntu nhận. `last_update` là millis trên ESP32, không phải Unix timestamp.

Hệ quả xác định từ code: mẫu mới khi tạo telemetry đã có age ít nhất 200 ms, chỉ còn dưới 100 ms trước ngưỡng web 300 ms. Trong khi telemetry mục tiêu cách nhau 150 ms và WebSocket khoảng 100 ms, có thể có khoảng dashboard ẩn giá trị giữa các report dù đọc IMU vẫn đang chạy. Đây là khả năng do lịch/điều kiện source; chưa có đo thời gian thực để kết luận mọi lần nhấp nháy đều vì cơ chế này. Lượt này ghi nhận, không sửa ngưỡng hoặc lịch đọc.

Mẫu không hợp lệ được gửi trục `null`; backend cũng xóa trục thành null khi quá hạn. app.js chỉ hiện accel/gyro khi `imu.valid`, từ kế khi `mag_valid`, định dạng hai số lẻ; nếu không thì `—`. Giá trị số 0 vẫn hiển thị được.

| Trạng thái | Tiêu chí hiện tại |
|---|---|
| ESP32 online | GET command hoặc telemetry hợp lệ cập nhật last_seen; tuổi last_seen dưới 2000 ms |
| Telemetry fresh | Có report, thiết bị online, tuổi report dưới 500 ms |
| IMU valid | Report fresh, firmware gửi valid và tuổi mẫu sau cộng thời gian cache dưới 300 ms |
| Dashboard mất luồng | Không nhận frame quá 750 ms; kiểm tra mỗi 200 ms, đóng socket và chuyển offline |

WebSocket `/ws/telemetry` gửi snapshot khoảng 100 ms/lần. Khi socket đóng, web thử nối lại sau 1000 ms. Giao diện hiện tại không polling `/api/imu` để cập nhật thường xuyên; REST `/api/status`, `/api/imu`, `/api/motors` vẫn có để kiểm tra thủ công.

IP và uptime lấy từ report ESP32, giữ lại khi thiết bị còn online dù report vừa stale; state chuyển UNKNOWN khi report không fresh. Online không đồng nghĩa telemetry hoặc IMU fresh, nên có thể thấy online nhưng UNKNOWN/không có IMU.

## 7. PWM và RPM trên web

`commanded_speed` là PWM logic được motor task đưa vào driver sau kiểm tra quyền chạy. `applied_pwm` là PWM điện có dấu driver đã ghi, sau invert và deadtime; đây không phải phản hồi đo điện áp hoặc tốc độ quay.

Firmware chính hiện `ENCODERS_ENABLED=false`, chân encoder −1 và counts/vòng=0. Telemetry chủ động gửi `encoder_valid=false`, `rpm=null` cho mọi bánh. Frontend hiện `—` là đúng với trạng thái này. Bài test encoder riêng không đồng nghĩa firmware chính đã đọc encoder. Không có PID hoặc chuyển PWM thành RPM đo.

## 8. Những điểm cần kiểm tra khi gặp lỗi

| Hiện tượng | Đối chiếu tiếp theo, chưa phải kết luận nguyên nhân |
|---|---|
| Giữ nút nhưng Browser STOP | Xem Network trình duyệt: thứ tự `/api/move` và `/api/stop`, status 409/503/timeout; đối chiếu epoch và sự kiện focus/pointer |
| Web đổi về STOP khi nhận frame | `render()` gọi stop nếu epoch hold khác epoch frame hoặc device offline; code hiện không lọc frame cũ theo seq, cần trace thứ tự HTTP/WebSocket để xác nhận race |
| STOP dù telemetry HTTP 200 | GET khác có thể lỗi, lệnh đã hết hạn, epoch thay đổi hoặc người dùng gửi STOP; ACK telemetry không cấp quyền MOVE |
| Poll/telemetry lỗi một lần | Firmware STOP và recovery handshake; backend không chuyển offline ngay nếu last_seen vẫn trong 2 giây |
| Không có PWM | Xem `[CONTROL]`: command, seq, remaining_ms, armed, requested_pwm, applied_pwm, stop_reason |
| WHO_AM_I/Underflow lỗi | Xem địa chỉ ACK, ID và status; kiểm tra breakout thực tế, nguồn, GND, mức SDA/SCL bằng dụng cụ phù hợp; không tự đổi điện áp/chân |
| IMU có số rồi bị ẩn | So tuổi mẫu với 300 ms, tuổi telemetry, chu kỳ POST thực tế và phần dự phòng 200 ms; đối chiếu log lỗi đọc |

Hiện `blur` và tab ẩn gọi STOP cả khi trang đó không giữ điều khiển; một tab khác có thể gửi STOP toàn cục. Đây là hành vi thấy trong source, chưa chứng minh là nguyên nhân lỗi trên robot cụ thể.

Chưa đo độ trễ GET/POST, chu kỳ IMU thực, thời gian watchdog, tín hiệu PWM, chiều bánh, bố trí con lăn X hoặc chất lượng bus I²C trong lượt này. Chỉ source không chứng minh thiết bị đang chạy đúng binary này. Khi thử thật cần xác minh nguồn/mức logic, GND chung, kê bánh và có cách ngắt nguồn motor.

## 9. Các file dùng để truy vết

| Phần | File chính |
|---|---|
| Nút/phím và render | `server/static/index.html`, `server/static/app.js` |
| REST/WebSocket | `server/api/routes.py`, `server/api/websocket.py` |
| Lệnh/epoch/heartbeat | `server/services/robot_service.py` |
| Cache/age/null | `server/services/telemetry_service.py` |
| Schema và timeout backend | `server/models/schemas.py`, `server/config.py`, `server/main.py` |
| HTTP/session/telemetry ESP32 | `src/communication/device_client.cpp`, `include/communication/device_client.h` |
| Wi-Fi/backoff | `src/communication/wifi_client.cpp`, `include/communication/retry_backoff.h` |
| Lease và bảng Mecanum | `src/communication/command_lease.cpp` |
| Task motor và snapshot IMU | `src/main.cpp`, `include/communication/types.h` |
| Driver motor | `src/drivers/motor_driver.cpp` |
| Driver IMU | `src/drivers/imu_driver.cpp` |
| GPIO, invert, chu kỳ | `include/config/pins.h`, `include/config/settings.h`, `include/config/network.h` |
| Environment/thư viện | `platformio.ini` |
