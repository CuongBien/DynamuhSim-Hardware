# Bảng 37. Các chỉ số đánh giá hiệu năng

Bảng 37 tổng hợp kết quả từ các phiên thử nghiệm ngày 17 và 30/12/2026. Độ trễ lệnh và tần số telemetry được đo tại các chủ đề ROS 2 trên Jetson. Các phép thử camera sử dụng cảm biến thật khi robot đứng yên và chưa kết nối ESP32.

| Chỉ số | Cách ghi nhận | Kết quả |
|---|---|---|
| Độ trễ lệnh | Chênh lệch thời điểm ghi cùng một thay đổi vận tốc từ `/cmd_vel_mux` đến `/dynamuhsim/cmd_vel` | 413 mẫu ghép được trên 506 lần đổi lệnh. Trung vị **33,82 ms**, P95 **48,31 ms**, lớn nhất **61,00 ms**. |
| Tần số telemetry | Số bản tin vận tốc bốn bánh hợp lệ trên `/dynamuhsim/joint_states` chia cho tổng thời gian ghi | 20.895 mẫu trong 1.176,52 s, tương đương **17,76 Hz**. |
| Tốc độ ảnh tới YOLO | Đếm ảnh màu tới YOLO theo số thứ tự ảnh camera ở cấu hình `jmid` | **Gần 15 ảnh/s**. Nhận 834/838 ảnh, thiếu 4 ảnh (0,48%). |
| Tỉ lệ đến đúng đích | Số lượt Nav2 báo thành công chia cho tổng số lượt bắt đầu, kể cả lượt bị hủy | **19/30 lượt (63,33%)**. Có 5 lượt thất bại và 6 lượt bị hủy. Nếu loại lượt bị hủy, tỉ lệ là 19/24 (79,17%). |
| Tỉ lệ dừng thành công | Đếm các lần lệnh chuyển từ vận tốc khác 0 về 0. Xác nhận khi cả bốn bánh báo 0 trong hai mẫu liên tiếp trước lệnh đi tiếp theo | **49/191 lần (25,65%)** trên toàn bộ các lần chuyển về 0. Trong nhóm giữ lệnh 0 ít nhất 1 s, **40/40 lần (100%)** được xác nhận. |
| Thời gian gián đoạn | Tính từ lúc ngắt tiến trình camera đến khi đầu ra điều khiển có lại lệnh đi | **4–6 s** để có lại lệnh đi. Lệnh dừng xuất hiện sau **0,35–0,37 s** kể từ lúc ngắt camera. |

## Cách đối chiếu số liệu

- **Lệnh, telemetry và dừng.** Hai rosbag ngày 17/12 nằm trong `~/bags/`. Chỉ ghép một thay đổi lệnh khi bản tin đầu ra kế tiếp khớp cả ba thành phần vận tốc, khác đầu ra trước đó và đến trước lần đổi lệnh tiếp theo. P95 tính trên toàn bộ các cặp đã ghép. Bản tin telemetry hợp lệ có đủ bốn vận tốc hữu hạn. Các phép đo này không bao gồm độ trễ từ giao diện web hoặc tần số cập nhật trên trình duyệt.
- **Xác nhận dừng.** Mỗi chuỗi lệnh 0 liên tục tính một lần. Ngưỡng giữ lệnh 1 s dùng để phân nhóm khi phân tích. Thời gian chờ xác nhận kết thúc khi có lệnh đi mới hoặc hết bản ghi. Trong 142 lần chưa đủ hai mẫu xác nhận, lệnh 0 kéo dài dưới 1 s. Không thể quy các lần này thành lỗi phanh hoặc suy ra tỉ lệ dừng khẩn cấp.
- **Điều hướng.** Lọc các phiên `~/.ros/log/2026-12-30-*/launch.log` có chạy `micro_ros_agent` và `bt_navigator`. Dùng mã tiến trình để đọc mỗi log `bt_navigator` một lần, đối chiếu `Begin navigating` với `Goal succeeded`, `Goal failed` và `Goal canceled`. Kết quả dựa trên xác nhận của Nav2. [Phiên 19 giờ 29](diagnostics/2026-12-30-nav-19h30/README.md) tính là một lượt bị hủy.
- **Camera.** Xem [kết quả thử nghiệm cấu hình jmid](CHAY_DEMO.md#đã-đo). Mốc phục hồi là lúc có lại lệnh đi, có thể muộn hơn thời điểm nhận được ảnh đầu tiên sau khi camera khởi động lại.

| Rosbag | Thời gian ghi (s) | Cặp lệnh / lần đổi | Mẫu telemetry | Dừng xác nhận / tổng số | Dừng xác nhận khi giữ lệnh 0 ít nhất 1 s |
|---|---:|---:|---:|---:|---:|
| `school_v2_20261217_133933` | 827,790 | 241/302 | 14.709 | 40/121 | 32/32 |
| `school_v2_20261217_135555` | 348,727 | 172/204 | 6.186 | 9/70 | 8/8 |
