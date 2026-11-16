# Chẩn đoán transport của `imu-accel`

Chỉ bài test dùng callback thay thế tại runtime. Không sửa SparkFun trong
`.pio/libdeps`, firmware chính, environment mặc định hoặc test motor/encoder.
PlatformIO vẫn ghim SparkFun 1.3.2. Nguồn đã đối chiếu:
`.pio/libdeps/imu-accel/SparkFun 9DoF IMU Breakout - ICM 20948 - Arduino Library/src/ICM_20948.cpp`.

## Những gì đã xác định từ mã

- `begin(Wire, true)` lưu `&Wire`, chọn địa chỉ 0x69, không gọi lại
  `Wire.begin()`. Test in lại `_addr` và kết quả so sánh con trỏ thực tế.
- Callback gốc bỏ qua kết quả `endTransmission()`; callback đọc trả
  `NoData` / `Data Underflow` khi `requestFrom` không trả đủ số byte.
- Wire 3.3.12 dùng cùng đường thực thi cho `requestFrom(addr, len)` và
  `requestFrom(addr, size_t(len), true)`. Thay overload không phải bản sửa
  nguyên nhân đã được chứng minh.
- `endTransmission(false)` của ESP32 chỉ chuẩn bị repeated-start;
  giao dịch kết hợp thực hiện trong `requestFrom`. `end_tx=0` chưa chứng minh ACK.
- `getWhoAmI()` cập nhật `imu.status`. Test chụp trạng thái ngay sau lần gọi;
  khi lỗi, giá trị trả về không được in như ID thực.

## Cách chạy chẩn đoán

Raw probe so sánh repeated-start và STOP ở cùng địa chỉ ACK, cùng Wire,
100 kHz, trước `begin`. Không tự đổi phương thức đọc dựa trên một probe.
`begin` xóa cache bank; sau đó test không truy cập bank bằng raw Wire nữa.

Lần đầu dùng debug sẵn của SparkFun để ghi bước khởi tạo gốc thất bại.
Log phần cứng đã xác nhận ID đúng ở cả hai mode trước `begin`, nhưng
`startupDefault` lỗi ở `sleep(false)` sau `swReset()` và `delay(50)`;
ghi bank ngay sau đó cũng lỗi (`end_tx=4`, lỗi khác, không phải mã NACK 2).
Chưa xác định được nguyên nhân điện/timing phía dưới từ mã lỗi tổng quát này.

Bản test chờ thêm 250 ms bằng `millis()` sau `begin`, không giao dịch trong
khoảng chờ và không gọi reset lần hai hoặc chạy lại `startupDefault`.
Đây là phép thử giả thuyết hồi phục sau reset, không phải khẳng định cảm biến
đã hỏng hay thời gian reset 250 ms là yêu cầu của datasheet.
Datasheet mô tả bit DEVICE_RESET và các thanh ghi nguồn ở
[mục 8.5–8.6](https://invensense.tdk.com/wp-content/uploads/2024/03/DS-000189-ICM-20948-v1.6.pdf).

Sau khoảng chờ, test đọc ID bằng callback gốc, rồi gắn callback chẩn đoán
và vô hiệu hóa cache để buộc chọn bank thật. Callback kiểm tra cả ghi,
gửi register, số byte trả về và số byte thực đọc.
Nếu ID hợp lệ và DEVICE_RESET đã xóa, test cấu hình accel/gyro độc lập,
không gọi lại khởi tạo magnetometer. Đọc lại PWR_MGMT_1/PWR_MGMT_2 xác nhận
reset, sleep, low-power và các bit tắt trục không còn bật.
Kết quả `begin` vẫn giữ nguyên và được in rõ; đường phục hồi này không được
báo là `begin` thành công. `[CONFIGURED]` chỉ xác nhận cấu hình, chưa phải
mẫu gia tốc. Chỉ sau burst mới hợp lệ mới có `[ACCEL]`.
Mọi lỗi transport/cấu hình/đọc vẫn giữ `sample=UNAVAILABLE` và retry có hạn.

Callback giữ repeated-start như thư viện, kiểm tra lỗi thay vì che giấu lỗi;
đây chưa phải bằng chứng đã sửa được nguyên nhân vật lý của thiếu byte.
Log có thể ảnh hưởng timing: nếu callback chẩn đoán đọc được còn callback
gốc không đọc được, cần kiểm tra lặp lại trước khi kết luận nguyên nhân.
Mỗi lần thử có tối đa 8 log transport thành công và 8 log lỗi; retry sau
5 giây. Debug nội bộ SparkFun chỉ bật ở lần thử đầu tiên.

Khi lỗi hãy gửi log từ `[I2C]`, các `[PROBE]` ở cả hai mode,
debug `startupDefault`, `[SETTLE]`, `[POWER]`, `[NATIVE]`, `[LIB-I2C]`, `[RECOVERY]` và
`sample=UNAVAILABLE`. Dòng READ chỉ rõ địa chỉ, bank, register, độ dài
yêu cầu, số byte `requestFrom`, `available`, số byte thực đọc.
Một WHO_AM_I đúng không chứng minh đọc burst gia tốc thành công.

Build và upload thủ công (chỉ nối một ESP32 để tự dò cổng):

```sh
~/.platformio/penv/bin/pio run -e imu-accel -j 1
~/.platformio/penv/bin/pio device list
~/.platformio/penv/bin/pio run -e imu-accel -j 1 -t upload
```

Khi đọc được, `[ACCEL]` xuất tối đa 5 Hz, gia tốc mg đổi sang m/s²
bằng `9.80665/1000`, có kiểm tra data-ready, trạng thái đọc và lỗi transport.
Không xuất lại dữ liệu cũ sau lỗi. GPIO16/17, nguồn và dây không thay đổi.
