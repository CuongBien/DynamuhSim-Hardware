# DynamuhSim_ESP32 — Tóm tắt ngữ cảnh và hiện trạng

Cập nhật ngày **08/11/2026**, múi giờ Việt Nam. Tài liệu dùng để tiếp tục công việc
ở lượt trao đổi sau. Đã kiểm tra lại `git status`, `git log` và diff hiện tại trước
khi viết; không chạy lại build/test trong lượt tạo tài liệu này.

## 1. Mục tiêu và ưu tiên của người dùng

Robot đã từng điều khiển được qua web. Ưu tiên cao nhất là giữ hành vi motor đang
hoạt động, chỉ sửa lỗi có bằng chứng, minimal diff và đúng phạm vi từng lượt.

Người dùng đã nhiều lần yêu cầu rollback vì sau thay đổi IMU/RPM, motor không còn
điều khiển được. Không được mặc định rằng “không sửa MotorDriver” đồng nghĩa motor
không bị ảnh hưởng: telemetry bị từ chối cũng có thể làm firmware STOP.

Yêu cầu gần nhất trước lượt viết tài liệu: tìm và sửa hồi quy do diff IMU vừa tạo;
không viết lại hệ thống, không bỏ quy tắc STOP để ép motor chạy.

## 2. Phần cứng và kiến trúc hiện có

- ESP32-S3, Arduino Framework, PlatformIO; platform `espressif32@8.0.0`.
- Environment firmware chính/default: `esp32-s3-devkitc-1`.
- Hai L298N, bốn motor GA25-379 và bánh Mecanum.
- ICM-20948 qua I²C: **SDA16, SCL17**, polling; không thêm dây INT.
- SparkFun ICM-20948 **1.3.2**, ArduinoJson **6.21.5**.
- ESP32 chạy Wi-Fi **Station**, không phải web server/AP trong kiến trúc hiện tại.
- FastAPI trên Ubuntu phục vụ web, ESP32 polling lệnh và POST telemetry.
- Địa chỉ người dùng cung cấp: Ubuntu `192.168.1.19:8000`, ESP32 từng có IP
  `192.168.1.10`. IP và trạng thái đang chạy cần xác minh lại, không coi là cố định.
- Cấu hình riêng trong `include/config/network_secrets.h` và `server/.env`.
  Không đưa SSID/password/token vào tài liệu hoặc log.

### GPIO và chiều motor phải giữ nguyên

Thứ tự vật lý dùng trong code: **FL, FR, RL, RR**.

| Bánh | PWM/EN | IN1 | IN2 | invert |
|---|---:|---:|---:|---|
| FL — trước trái | 14 | 8 | 9 | true |
| FR — trước phải | 12 | 4 | 5 | false |
| RL — sau trái | 15 | 10 | 11 | true |
| RR — sau phải | 13 | 6 | 7 | false |

L298N #1 điều khiển bên phải; #2 điều khiển bên trái. Theo quan sát người dùng,
tiến cần điện − ở bên trái, điện + ở bên phải. Driver điện + tương ứng
IN1=HIGH/IN2=LOW; điện − là IN1=LOW/IN2=HIGH. Invert áp dụng đúng một lần tại driver.

| Lệnh | Dấu logic FL, FR, RL, RR |
|---|---|
| FORWARD | + + + + |
| BACKWARD | − − − − |
| STRAFE_LEFT | − + + − |
| STRAFE_RIGHT | + − − + |
| ROTATE_LEFT | − + − + |
| ROTATE_RIGHT | + − + − |

Bảng giả định bố trí con lăn X phù hợp; chưa xác nhận độc lập cách lắp thực tế.
Không đảo motor để làm encoder count dương. Cùng PWM không bảo đảm cùng RPM.

## 3. Các mốc công việc và rollback

1. Đã có firmware modular và backend Ubuntu. Giai đoạn đầu ESP32 chưa có client
   mạng hoàn chỉnh nên web offline; sau đó đã triển khai kết nối Station,
   telemetry, polling và đồng bộ STOP.
2. Đã xử lý nhiều lượt HTTP timeout/STOP handshake. Người dùng từng gửi log
   HTTP −1/−11, 409 và session thay đổi liên tục; về sau có log GET/POST 200,
   session ổn định. Không coi các log lịch sử là bằng chứng của lỗi hiện tại.
3. Đã tạo test motor độc lập `motor-sequence`: START mới chạy, STOP/! hủy,
   FR → RR → FL → RL, các pha FAST 70% / SLOW 35% / STOP có thời hạn. Người dùng
   xác nhận bài test đã chạy cả bốn motor.
4. Đã có test encoder riêng, mặc định cần xác nhận chân/mức logic trước khi bật;
   người dùng từng đọc được count thật. Điều đó không chứng minh firmware chính
   đã đo encoder/RPM. Tích hợp RPM vào firmware chính đã bị yêu cầu rollback.
5. Đã có test IMU độc lập `imu-accel`. WHO_AM_I trực tiếp từng đọc được **0xEA
   tại 0x69**, còn 0x68 không ACK; SparkFun begin từng báo Data Underflow dù probe
   thành công. Có lúc cả hai địa chỉ không ACK. Chưa xác định chắc lỗi phần cứng.
6. Đã lưu baseline điều khiển web sau rollback RPM vào commit **`13025a4`**,
   tag theo lịch sử trao đổi **`working-web-motors-v1`**.
7. Các lượt sửa đồng thời web/IMU sau baseline đã bị người dùng yêu cầu quay lại.
   Những lần rollback yêu cầu không lưu đã hủy thay đổi tương ứng, không tạo
   commit/stash mới cho chúng. Không được tự khôi phục lại các bản sửa đã hủy.
8. Lượt IMU gần nhất chỉ sửa IMU; sau đó người dùng báo motor lại không chạy.
   Lượt sửa hồi quy tiếp theo đã bỏ năm trường IMU mới khỏi gói gửi để tương thích
   backend cũ. **Chưa có phản hồi chạy phần cứng sau bản sửa tương thích này.**

## 4. Trạng thái Git hiện tại

`HEAD` vẫn là **`13025a4` — Save working web motor control baseline after RPM rollback**.
Các sửa IMU và bản sửa tương thích bên dưới **chưa commit**.

Tám file tracked đang khác HEAD:

```text
include/communication/types.h
include/config/settings.h
include/drivers/imu_driver.h
server/models/schemas.py
server/services/telemetry_service.py
server/static/app.js
src/communication/device_client.cpp
src/drivers/imu_driver.cpp
```

Các file/thư mục untracked trước khi thêm tài liệu này:

```text
docs/web_motor_imu_flow.md
server/tests/imu_fakes/
server/tests/imu_freshness.cpp
server/tests/test_imu_freshness.py
server/tests/test_imu_render.cjs
server/tests/test_imu_wire_compat.py
```

`docs/web_motor_imu_flow.md` mô tả baseline trước sửa IMU, được giữ qua rollback.
Không dùng tài liệu đó thay cho kiểm tra source hiện tại. Tài liệu tóm tắt này là
file mới bổ sung của lượt hiện tại.

## 5. Code IMU đang giữ lại

- Đọc IMU mục tiêu mỗi 20 ms trong Arduino loop; motor task và network task riêng.
- Wire SDA16/SCL17, 100 kHz, timeout 20 ms; probe 0x68 rồi 0x69, yêu cầu WHO_AM_I=0xEA.
- `begin(Wire, address == 0x69)` dùng **bit AD0**, không truyền nguyên địa chỉ.
- Giữ fallback sáu trục nếu từ kế không khởi tạo được nhưng identity/cấu hình hợp lệ.
- Không đổi timestamp lúc khởi tạo; chỉ mẫu mới thành công và sáu trục hữu hạn
  mới cập nhật giá trị/timestamp/counter.
- Tách DRDY=0 với đọc thiếu byte bằng register INT_STATUS_1 qua callback đã gắn
  của SparkFun; chọn bank bằng API thư viện để giữ cache nhất quán.
- Chưa có mẫu mới trong thời gian ngắn: giữ mẫu cuối đến khi quá hạn.
- Ngưỡng stale giữ **300 ms**. Không reset chỉ vì stale 300 ms.
- Không có mẫu kéo dài 5 giây: `NO_SAMPLE_TIMEOUT`; lỗi đọc liên tục 2 giây:
  `BUS_ERROR_TIMEOUT`; sau đó chờ retry IMU 2 giây trước probe/init lại.
- Accel chuyển mg sang m/s² bằng `9.80665/1000`; gyro °/s; không trừ trọng lực.
- Từ kế có validity riêng, không làm mất accel/gyro chỉ vì từ kế unavailable.
- `[IMU][READ]` giới hạn khoảng 2 giây/lần: initialized, connected, status, code,
  sample_seq, age_ms, valid, reason, updates, max_update_gap_ms.

### Tuổi mẫu và web

- Đã bỏ việc cộng cố định 200 ms trong phần đóng gói IMU.
- ESP32 gửi tuổi thực từ mẫu thành công cuối đến lúc tạo report.
- Backend cộng thời gian giữ report bằng clock monotonic; không so millis ESP32
  trực tiếp với timestamp Ubuntu.
- Chu kỳ danh định: đọc 20 ms, telemetry 150 ms, WebSocket khoảng 100 ms.
  Tổng khoảng 270 ms chưa gồm đầy đủ jitter/độ trễ truyền; ngưỡng 300 ms vẫn khá sát.
- Chưa đo chính xác thời gian tạo report → nhận tại Ubuntu → nhận tại browser.
- Frontend chỉ đổi nhãn vùng IMU; số 0 vẫn hiển thị, stale bị ẩn thành “—”.

## 6. Hồi quy tương thích JSON đã tái hiện và bản sửa mới nhất

Lượt sửa IMU đã thêm năm khóa vào JSON gửi lên:

```text
initialized, has_sample, sample_seq, read_status, read_error
```

Schema backend tại `13025a4` có `extra="forbid"`, nên từ chối năm khóa này.
Đã tái hiện bằng **đoạn đóng gói thật trong device_client.cpp + ArduinoJson**:
schema cũ báo năm lỗi `extra_forbidden`; endpoint mô phỏng schema cũ trả HTTP 422.

Trong firmware, telemetry lỗi/ACK không hợp lệ dẫn tới
`invalidate("Backend telemetry unavailable")` → backendReady=false, generation tăng,
yêu cầu STOP. Cơ chế này giữ nguyên, không bị vô hiệu hóa.

Bản sửa hồi quy mới nhất chỉ thay production code ở `src/communication/device_client.cpp`:

- Bỏ năm khóa mới khỏi JSON gửi, dùng lại wire contract cũ.
- Giữ tuổi mẫu thực, không phục hồi phần cộng 200 ms.
- Kiểm tra finite khi đóng gói: accel/gyro không hữu hạn làm mẫu invalid và trục
  thành null; từ kế không hữu hạn chỉ làm từ kế invalid.
- Không thay HTTP timeout, endpoint, retry mạng, session, TTL hoặc STOP.

**Giới hạn quan trọng:** không truy cập được OpenAPI của backend đang chạy tại
`192.168.1.19:8000` khi kiểm tra. Lỗi tương thích đã chứng minh bằng test, nhưng
chưa xác nhận backend thực tế của người dùng còn chạy schema cũ hay không.
Không được khẳng định đây chắc chắn là toàn bộ nguyên nhân motor không chạy.

Sau bản sửa tương thích, metadata mới vẫn có trong RAM/Serial nhưng **không còn
truyền qua JSON**. Backend mới vẫn nhận được report cũ và suy ra trạng thái cơ bản
từ connected/valid/age/last_update; không có sample_seq hoặc read_error thực từ
firmware trên web. Muốn chẩn đoán chi tiết phải lấy Serial. Đây là giới hạn hiện tại.

## 7. Kiểm thử đã thực hiện

Kết quả của lượt sửa hồi quy gần nhất, không phải kết quả chạy mới ngày viết tài liệu:

- **10 test pytest PASS**, gồm serialization thật, schema cũ/mới, endpoint cũ trả
  422 với khóa thêm, ACK 200 sau sửa, null/stale/lỗi đọc, NaN/Infinity và xác nhận
  nhận telemetry hợp lệ không tự thu hồi lệnh FORWARD trong test.
- Test Node frontend hiện có PASS; test render IMU riêng PASS.
- Payload test không overflow `StaticJsonDocument<2048>` trên host; pool dùng
  1.581 byte trước bỏ metadata, 1.421 byte sau sửa. Đây là số đo host trong test,
  không phải đo RAM trực tiếp trên ESP32.
- Build environment chính **một lần SUCCESS, 16,02 giây**;
  RAM 48.744 byte, flash 1.143.016 byte.
- Không upload, không chạy motor, không mở server/Serial Monitor vô hạn.
- Đã soát: main/motorTask/mailbox, MotorDriver, mixer, GPIO/invert, enable,
  CommandLease, network config, backend control/session và WebSocket không đổi.
  app.js chỉ khác phần nhãn IMU so với baseline.

Các kết quả 46 test hoặc build khác ở những lượt sửa web/IMU cũ không đại diện cho
code đang giữ, vì các bản đó đã bị rollback.

## 8. An toàn và các phần không được tự mở rộng

- Boot STOP; motor task kiểm tra mỗi 5 ms, lease firmware tối đa 400 ms,
  TTL người điều khiển mặc định 300 ms; không bỏ watchdog dưới yêu cầu 500 ms.
- HTTP polling thành công không chứng minh người dùng còn giữ nút.
- Mất mạng, lỗi telemetry/command hoặc hết hạn vẫn STOP; không replay MOVE cũ.
- Encoder firmware chính vẫn disabled, RPM=null/“—”; không thêm PID, encoder,
  INT, ROS 2 hoặc thay Jetson trong nhiệm vụ hiện tại.
- Các race web từng phân tích (frame epoch cũ, tab rảnh blur gửi STOP) đã có ở
  baseline. Bản sửa chúng từng bị rollback; không coi là đã sửa trong source này.
  Chỉ xử lý nếu có bằng chứng và được mở phạm vi ở lượt tiếp theo.
- Không suy an toàn nguồn/logic từ board ID hoặc nguồn encoder 5 V. GPIO35–37 có
  thể bị bộ nhớ chiếm tùy module; mapping encoder đề xuất chưa phải cấu hình chính
  đã xác minh. Không tự bật chân/pull-up.

## 9. Việc tiếp theo cần làm

1. Xác nhận firmware được nạp đúng environment chính và backend thực tế đang dùng
   source/schema nào. Việc build chỉ tạo binary, không chứng minh binary đã chạy.
2. Sau khi người dùng tự nạp bản sửa tương thích, lấy log một lần giữ Tiến rồi thả,
   khi robot đã kê bánh, nguồn/GND được xác minh và có cách ngắt nguồn motor.
3. Thu khoảng 10 giây log cùng thời điểm:
   - ESP32 `[SERVER]`: GET/POST, status, json, command, seq, ttl_ms, remaining_ms.
   - ESP32 `[CONTROL]`: requested_pwm, applied_pwm, armed, stop_reason.
   - Dashboard: stop_reason/error; Network browser: status/body MOVE và STOP.
   - IMU: `[IMU][READ]` để phân biệt read error, không có mẫu và stale.
4. Nếu POST 422, cần nội dung validation lỗi từ backend; nếu POST 200 mà vẫn STOP,
   truy tiếp command lease/stop_reason theo log, không mặc định vẫn do schema.
5. Chưa có bằng chứng phần cứng hết lỗi I²C. WHO_AM_I thành công không chứng minh
   đọc burst gia tốc hoặc kết nối lâu dài ổn định.

Lệnh thủ công cho firmware chính:

```bash
~/.platformio/penv/bin/pio device list
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1 -t upload
```

Nếu có nhiều cổng, chọn cổng thật từ danh sách rồi thêm `--upload-port` với giá trị
thực; không dùng nguyên placeholder. Environment `motor-sequence` và `imu-accel`
là test riêng, không dùng thay firmware điều khiển web.

## 10. Quy tắc cho lượt làm việc sau

Đọc diff trước khi sửa. Không reset/restore toàn bộ, không xóa file untracked hoặc
thay đổi khác nếu chưa xác định chúng thuộc lượt nào. Không tự stash/commit khi
người dùng yêu cầu hủy thay đổi không lưu. Giữ secrets riêng ngoài Git.

Chỉ đọc file trực tiếp liên quan; tránh quét toàn repo, `.pio/`, `.git/`, dependency
và build output. Ngoại lệ: đọc đúng implementation API cần đối chiếu hoặc dùng
ArduinoJson thật để test serialization. Test có timeout; build chính tối đa một
lần sau sửa khi được yêu cầu. Không tự upload, chạy motor hay mở tiến trình vô hạn.
