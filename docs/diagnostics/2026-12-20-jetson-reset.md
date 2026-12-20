# Điều tra Jetson khởi động lại ngày 20/12/2026

Chưa xác định nguyên nhân gốc. Không kết luận OOM hoặc hỏng adapter chỉ từ hiện
tượng khởi động lại. Người vận hành xác nhận adapter 45 W đi kèm Jetson, hub USB
lấy điện từ Jetson. Máy đang dùng MAXN_SUPER, mode ID 2. Mode 15 W là ID 0 trong
cấu hình nvpmodel hiện có. Chưa tự đổi chế độ công suất.

## Dữ liệu thu được

- Hai boot ID liên tiếp khác nhau, xác nhận máy đã khởi động lại.
- Bản ghi trước reset mang boot ID `9912bf8b-03fe-4141-a98b-21b3f65fe73d`.
  Mẫu cuối ở uptime 726,44 giây có MemAvailable 2.981.816 KiB, khoảng 2,84 GiB,
  SwapFree 8.385.532 KiB và bộ đếm oom_kill bằng 0. Đây là mẫu trước reset,
  không loại trừ hoàn toàn một đột biến xảy ra sau mẫu cuối.
- Boot kế tiếp có reset_reason `SYS_RESET_N`. Dấu này không tự xác định
  adapter thiếu công suất, sụt áp hay nút/đường reset bị tác động.
- Không còn journal của boot trước. Nhiệt độ khoảng 49–50°C và bộ đếm OC bằng
  0 được đọc sau khi khởi động lại, không dùng để loại trừ sự cố của boot trước.
- VDD_IN khoảng 5,024 V là đường nguồn của module, không phải số đo điện áp
  adapter tại jack DC. Không diễn giải thành adapter 19 V bị tụt còn 5 V.

## USB và nhiệm vụ hai camera

| Thiết bị | Kết nối hiện tại | Vai trò |
|---|---|---|
| RealSense D435i, VID:PID 8086:0b3a | USB 3, 5 Gb/s | RGB và depth cho nhận diện người, dự báo, kiểm tra vật cản/sàn |
| Wed Camera, VID:PID 32e6:9221 | USB 2, 480 Mb/s | Chụp một ảnh sau khi goal thành công để OCR phòng rồi gửi thông báo |

Thử ngắn đồng thời nhận được 91 cặp RGB/depth của D435i trong khoảng 7 giây
và 6 khung webcam. Không có lỗi reset/disconnect USB trong khoảng thử. Webcam
ở cấu hình hiện có 1920×1080 MJPEG chạy khoảng 1,5 FPS khi chạy riêng và khi
cùng D435i. Các bài thử đã đóng camera sau khi kết thúc. Pipeline social không
mở webcam rời. Chưa có phép đo chứng minh điện áp vẫn ổn định khi chạy đủ stack.

## Khôi phục và thay đổi phần mềm

- Phát hiện rgbd_obstacle_cloud_node và traversability_grid_test 0 byte sau
  reset. Đã clean-build riêng package navigation với một worker, kiểm tra
  native ELF, chạy CTest và đồng bộ các file runtime đã kiểm tra xuống đĩa.
- Setup dùng lại cache TensorRT hợp lệ. Không thực hiện tactic search mỗi lần
  setup. Có cờ --force khi cần tái tạo engine chủ động.
- Demo kiểm tra native ELF trước khi khởi động ROS để chặn file trống/cụt.
- Log setup/demo và mẫu RAM được lưu ở ~/.local/state/dynamuhsim/logs.
  Bộ ghi mới bổ sung điện áp/dòng module và nhiệt độ, lấy mẫu mỗi giây, fsync
  từng mẫu. Bộ lấy mẫu phần mềm không đo được mọi xung sụt áp rất ngắn.
- Đo STGCNN riêng khoảng 590 MB RSS. Bỏ bớt context không giảm RSS đáng kể,
  nên không thay đổi cơ chế graph dựa trên suy đoán rằng 12 context gây OOM.
- Chưa coi các thay đổi này là bằng chứng đã chữa được việc reset toàn máy.

## Tài liệu đối chiếu

- [NVIDIA giải thích các mã reset của Orin](https://forums.developer.nvidia.com/t/how-to-get-the-power-up-reason-on-orin/241365).
- [NVIDIA mô tả SYS_RESET của Orin Nano](https://forums.developer.nvidia.com/t/sys-reset-pin-function-related-issues/299152/3).
- [NVIDIA hướng dẫn phần cứng Orin Nano Developer Kit](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/hardware_layout.html).
- [NVIDIA mô tả bộ đo INA3221 và các đường nguồn module](https://docs.nvidia.com/jetson/archives/r36.5/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html).
