# Kiểm tra phần cứng trên Jetson trước khi chạy

Script tự đo từng thiết bị, đo tổng hợp, tùy chọn thử động cơ, rồi xuất CSV để đưa cho AI đánh giá. Ngưỡng PASS/FAIL được chấm ngay trên Jetson, AI là lớp soát thứ hai.

## 1. Kiểm tra bằng tay (phần mềm không đo được)

- [ ] Đo điện áp pin, đầu ra 12 V cấp L298N và 5 V cấp ESP32 bằng đồng hồ. Đối chiếu [sơ đồ nối chân](../../DynamuhSim_Tang1_SoDoNoiChan.md).
- [ ] GND chung chắc chắn, không có dây hở hoặc nóng, giắc IMU và encoder cắm chặt.
- [ ] Bốn bánh quay trơn bằng tay khi tắt nguồn, ốc bánh chặt.
- [ ] Công tắc ngắt nguồn motor hoạt động và nằm trong tầm tay.

## 2. Đo cảm biến và tổng hợp (motor không quay, khoảng 1,5 phút)

Ngắt nguồn motor, đặt xe đứng yên trên mặt phẳng, cách tường 0,5 đến 5 m, đủ sáng.

```bash
bash stop_robot.sh
```

```bash
bash hardware_tests/jetson_check/run_hw_check.sh
```

`stop_robot.sh` dừng mọi phiên robot cũ, kể cả web bridge. Script kiểm tra không tự tắt phiên nào khác, chỉ báo lỗi nếu cổng đang bị giữ.

## 3. Đo đầy đủ, có thử động cơ

Chỉ làm sau khi bước 2 không còn FAIL. **Kê xe để cả 4 bánh rời mặt đất.** Script đo lại cảm biến trước. **Chỉ gõ `KE XONG` khi script hỏi**, chữ gõ sớm bị bỏ qua. Sau đó script cho bánh quay từng xung khoảng 2 giây ở 0,2 m/s và hỏi bạn thấy bánh nào quay.

```bash
bash hardware_tests/jetson_check/run_hw_check.sh --motors
```

Script không cho motor chạy nếu còn lỗi quan trọng hoặc có nguồn khác phát `/dynamuhsim/cmd_vel`. Nó dừng khi mất encoder, bánh không quay hoặc vượt 20 rad/s. Nếu có gì bất thường, **ngắt nguồn motor trước**, rồi mới Ctrl+C.

## 4. Lấy CSV và hỏi AI

Kết quả nằm trong `~/hw_check_logs/<thời gian>/`, kèm gói `.tar.gz`. Tải các file CSV lên AI và dán nội dung `PROMPT_AI.md`. CSV không chứa IP hay tên máy.

| Kết luận tại chỗ | Ý nghĩa |
|---|---|
| `READY` | Đủ mọi pha, đạt mọi mục |
| `READY_WITH_WARNINGS` | Đủ mọi pha, có cảnh báo cần xem |
| `INCOMPLETE` | Chưa đo đủ. Bước 2 luôn ra kết quả này vì chưa thử motor |
| `NOT_READY` | Có lỗi quan trọng, không chạy xe |

## Khi ESP32 không trả lời

Script tự nghe cổng ESP32, reset nó một lần rồi ghi kết luận ở `esp32.uart_probe`: `NOT_MICROROS` (sai firmware), `OLD_BAUD` (firmware cũ 115200 hoặc 460800, cần nạp lại bản 921600), `SILENT` (không nguồn hoặc hỏng), `BOOTLOADER`, `BOOT_LOOP`, `RECOVERED_BY_RESET` (chạy lại script) hoặc `MICROROS_ALIVE` (lỗi phía Agent). Với `--motors`, script dừng sớm vì chưa thể thử motor.

## Tùy chọn

- `--only base,lidar`: chỉ đo vài pha trong `static,base,lidar,camera,system`.
- `--system-duration 600`: đo tổng hợp 10 phút để tìm lỗi nguồn, nhiệt hoặc USB xuất hiện muộn. Nên chạy một lần trước khi cho xe di chuyển, vì Jetson từng tự khởi động lại.
- `--attach`: đo hệ thống đang chạy, không mở driver.

## Giới hạn

Bài đo không chạy YOLO/STGCNN nên chưa thử nguồn ở tải tối đa. Motor chạy không tải nên chưa thử lực kéo trên sàn. IMU từng lỗi khi bật nguội: ngắt hẳn nguồn rồi chạy `--only base` lại 5 lần để xác nhận. Các ngưỡng là mức ban đầu theo cấu hình repo, chưa hiệu chỉnh trên xe thật.
