# Báo cáo lỗi IMU ICM-20948 trên PBL6

**Ngày 15/12/2026** · Jetson `10.145.89.12` · ROS 2 Jazzy

## Kết luận

**Lỗi đã xác nhận nằm ở bước ESP32 dò địa chỉ IMU qua I²C.** Trong trạng thái lỗi, phép dò `0x68` và `0x69` đều trả mã Wire `2`. Driver chưa đọc được `WHO_AM_I`, nên không khởi tạo và không tạo mẫu để truyền lên Jetson. Agent vẫn kết nối, thời gian vẫn đồng bộ và encoder vẫn hoạt động.

**Nguyên nhân gốc chưa xác định.** Cùng bản firmware có lượt bật nguội đọc được IMU và lượt bật nguội không nhận được phản hồi hợp lệ. Chưa có phép đo đồng thời nguồn và dạng sóng I²C tại breakout trong lần lỗi để phân biệt lỗi nguồn, dây, cấu hình module hay giao dịch từ ESP32.

## Bằng chứng

| Phép thử | Kết quả |
|---|---|
| Standalone `imu-live`, lượt đầu | `0x69` ACK và `WHO_AM_I=0xEA`. Cấu hình polling gặp `Data Underflow`, chưa có mẫu. |
| Standalone `imu-live`, lượt sau | 2.964 mẫu accel/gyro trong 59,3 giây, gần 50 Hz, 0 mẫu lỗi và 0 lỗi I²C trong cửa sổ đo. Từ kế chưa đạt độ ổn định tương đương. |
| Micro-ROS chẩn đoán sau nạp và reset | Jetson nhận 1.036 mẫu trong 65 giây. Firmware có mẫu đầu sau khoảng 1,48 giây từ boot. Bridge báo `LIVE`. |
| Bật nguội với cùng image, lượt đạt | Người tại robot xác nhận đã ngắt đủ các đường cấp nguồn đã biết. Firmware có mẫu đầu sau khoảng 1,50 giây. Jetson nhận 1.000 mẫu trong 60 giây, sequence tăng đều và bridge báo `LIVE`. |
| Lần khởi động tiếp theo bị lỗi | `sda=1 scl=1 probe=2/2 id=-1/-1 begin=-1 cfg=-1`. Không có mẫu. Bridge báo IMU `UNAVAILABLE`, encoder `LIVE`. |
| Lượt kiểm tra hai chặng gần nhất | 10 bản tin diagnostics và 0 mẫu IMU trong 12 giây. Sau 1.538 lượt dò, `imu_initialized=false`, `PROBE_NACK_ADDR`, sequence vẫn bằng 0. |

Firmware chẩn đoán đã được xác minh trên flash. SHA-256 của image `esp32s3_microros` là
`70e61d444e4fef61fd479cce8fab0dae1c3f0df44eae93a1659beefdc9aa668f`.
Mã nguồn và ELF xác nhận SDA GPIO16, SCL GPIO17, 100 kHz, dò hai địa chỉ và đọc theo polling. Mã Wire `2` gộp `ESP_ERR_NOT_FOUND` và `ESP_FAIL` trong Arduino core đang dùng. Trạng thái này cho biết phần mềm không nhận ACK hợp lệ, nhưng cần dạng sóng để xác nhận chính xác điều gì xảy ra trên dây. Mức nghỉ cao phía ESP32 chưa chứng minh xung đến được breakout.

Lỗi `Data Underflow` của một lượt standalone xảy ra **sau ACK và đọc đúng ID**. Lỗi đang theo dõi hiện dừng **ở bước dò địa chỉ**, nên hai triệu chứng phải được kiểm tra riêng. Nhật ký standalone cũ trong `imu_standalone.zip` cũng có một lượt cả Wire và I²C phần mềm đều không tìm được ACK. [Quy trình và cách đọc diagnostics](microros_jetson.md#pbl6-xử-lý-imu-mất-phản-hồi-sau-khi-cấp-nguồn)

## Đề xuất sửa theo kết quả đo

| Ưu tiên | Phép thử phân biệt | Cách sửa nếu kết quả xác nhận |
|---|---|---|
| 1. Nguồn và GND tại breakout | Đo VCC–GND ngay tại breakout trong lúc đang lỗi. Nếu có oscilloscope, ghi cả lúc ngắt và cấp nguồn để thấy sụt áp, lên nguồn chậm hoặc còn được cấp qua USB. Ghi model breakout và cách cấp nguồn. | Sửa đầu nối hoặc đường nguồn/GND nếu điện áp sai hoặc không ổn định. Nếu còn nguồn khi tưởng đã tắt, xác định đường cấp còn lại và sửa cấu hình cấp nguồn theo sơ đồ của board. |
| 2. SDA/SCL và đầu nối | Bắt SDA/SCL tại GPIO16/17 và tại breakout trên các lần dò `0x68`/`0x69`. So sánh mức nghỉ, sườn lên và bit ACK ở xung SCL thứ chín. | Sửa hoặc thay dây/giắc nếu xung bị mất hoặc méo giữa hai đầu. Nếu mức cao hoặc sườn lên sai, đối chiếu pull-up và bộ chuyển mức với sơ đồ module trước khi thay linh kiện. |
| 3. Chọn địa chỉ và thử chéo module | Xác nhận AD0 thực tế trên breakout. AD0 thấp dự kiến ở `0x68`, trong khi lượt tốt đọc được ở `0x69`. Nếu nguồn và dạng sóng đến module đều đúng mà vẫn thiếu ACK, thử breakout tương thích đã biết tốt trên cùng dây và firmware. | Sửa cấu hình AD0 hoặc chế độ giao tiếp nếu sơ đồ và phép đo xác nhận sai. Nếu module thay thế chạy ổn qua các lần bật nguội trên cùng đường dây, thay module cũ. |
| 4. Firmware khởi tạo | Nếu thấy ACK, ghi giao dịch chọn bank, đọc `WHO_AM_I` và mã `begin/cfg`. Nếu chỉ probe đầu thất bại và các lượt sau luôn thành công sau khi nguồn ổn định, đo thời gian ổn định trước khi thay timing. | Chỉ chỉnh bước đã tái hiện lỗi và có test hồi quy. Bản hiện tại đã thử mỗi 2 giây, từng lặp trên 1.500 lần trong trạng thái lỗi, nên tăng thời gian chờ một cách phỏng đoán không giải thích được quan sát hiện tại. |

Ưu tiên bắt **VCC, SDA và SCL đồng thời tại breakout trong lần bật nguội bị lỗi** và lưu ít nhất một giao dịch dò. Nếu chỉ có đồng hồ, bắt đầu bằng VCC–GND tại breakout và đối chiếu đầu nối khi đã ngắt mọi nguồn. Điện áp đầu vào và mức logic phải theo đúng model breakout. Chân `VDDIO` của chip ICM-20948 có dải 1,71–1,95 V. [Datasheet TDK](https://www.invensense.tdk.com/en-us/products/9-axis/icm-20948) · [Đặc tả I²C NXP, mục 3.1.6](https://www.nxp.com/docs/en/user-guide/UM10204.pdf)

## Tiêu chí đóng lỗi

1. Ngắt nguồn công suất động cơ trong suốt phép thử. Xác nhận ESP32 và IMU đã thực sự mất nguồn giữa các lượt, kể cả khả năng USB vẫn cấp điện.
2. Đạt **5 lần bật nguội liên tiếp**, mỗi lần tự khởi tạo, không bấm RESET và không nạp lại. Lưu thời gian tới mẫu đầu tiên, trạng thái và sequence của từng lượt.
3. Mỗi lượt có `imu_initialized=true`, `imu_status=OK`, sequence tăng đều, Jetson nhận mẫu mới liên tục ít nhất 60 giây và bridge báo `LIVE`. Giữ Manual khóa cho đến khi đạt đủ. [Trình tự kiểm thử tại PBL6](microros_jetson.md#xác-nhận-dùng-được-qua-các-lần-bật-nguội)
