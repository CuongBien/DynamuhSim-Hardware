# Lỗi lần chạy 19:29, 30/12/2026 (chưa phân tích)

**Hiện tượng nhìn thấy:** _(chưa ghi, log không cho biết robot đã làm gì)_

## Diễn biến theo log
| Giờ | Sự kiện |
|---|---|
| 19:29:10 | Bật launch, map `e2_tang2` |
| 19:29:58 | Đặt pose đầu (21.18, 1.54), hướng 180° |
| 19:30:26 | Nhận đích: (21.15, 1.50) → (1.25, 0.25) |
| 19:31:42 | Đích bị hủy từ client sau 76 giây, chưa tới nơi |
| 19:32:05 | Ctrl-C |

## Dấu hiệu trong log
- Nav2 không báo hỏng: có đường mới khoảng mỗi giây, `behavior_server` không ghi lần lùi thoát kẹt nào.
- `social_stgcnn`: 29 cảnh báo `Duplicate or out-of-order observation timestamp`, 9 cảnh báo `Expected fresh observations in the ROS clock`, rải suốt lần chạy.
- `controller_server`: 8 lần không đạt 20 Hz, thấp nhất 14,9 Hz.
- `amcl`: 1 cảnh báo lệch thời gian TF khoảng 28 ms lúc đặt pose đầu.
- `ekf`: trễ nhịp, chủ yếu lúc khởi động.
- Các dòng `process has died, exit code -2` là do Ctrl-C.

## Dữ liệu
- `logs/run_1929/`: log các node. `*.log` bị `.gitignore` nên chỉ nằm trên máy này.
- `logs/git.txt`, `logs/uncommitted.patch`: commit và thay đổi chưa commit lúc ghi (không gồm file mới `check_map_specks.py`).
- Không tìm thấy rosbag trong thư mục đã quét, nên không xem lại được costmap, `/cmd_vel` hay vị trí robot.
