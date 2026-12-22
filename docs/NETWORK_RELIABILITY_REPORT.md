# Độ tin cậy mạng Website ↔ Jetson — phía Hardware

Báo cáo đầy đủ (kiến trúc trước/sau, nguyên nhân gốc, bảng lỗi, benchmark, kết quả test, rollback) nằm ở repo Website:
`DynamuhSim-Website/docs/NETWORK_RELIABILITY_REPORT.md` và `docs/NETWORK_TROUBLESHOOTING.md` (nhánh `feat/refactor-website`).

## Thay đổi trong repo này (`feat/refactor-hardware`)

| File | Thay đổi | Lý do |
|---|---|---|
| `start_web_nav.sh` | `export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"` sau khi source workspace | ROS 2 Jazzy mặc định SUBNET ⇒ DDS discovery/multicast đi ra hotspot 2.4 GHz. Website chỉ nói chuyện với ROS qua HTTP bridge trên chính Jetson nên không cần DDS qua Wi-Fi. `start_social_demo.sh` và docs đã dùng LOCALHOST từ trước. |
| `start_web_robot.sh` | Như trên | Như trên |

Đây là **hardening**: chưa đo trên hotspot thật để chứng minh DDS gây rớt mạng. Có thể ghi đè bằng cách export giá trị khác trước khi chạy script.

## Không thay đổi (cố ý)

- Arbiter / CommandOwner: dead-man `command_timeout_s` 1.0 s (`control_owner.yaml`), mux web 0.35 s, cơ chế lease/sequence.
- Collision Monitor, giới hạn vận tốc, safety interlock.
- SLAM, Nav2 (`nav2_mecanum.yaml`), keepout mask, perception, Social-STGCNN, tần số topic nội bộ.
- micro-ROS agent qua serial với ESP32, firmware.

## Hành vi an toàn khi mất mạng (đã kiểm tra trong code `dynamuhsim_control/arbiter.py`)

- Không có heartbeat/command mới trong 1.0 s ⇒ `output()` gọi `stop('Control dead-man expired')`, xoá lease, sequence và lệnh.
- Token cũ sau đó bị từ chối (`Invalid or expired ownership`) ⇒ không tự cấp lại quyền; website phải claim lại.
- Sequence không tăng ⇒ `Sequence must increase`. Phía website nay gắn `X-Request-ID` để bridge trả lại kết quả cũ thay vì gửi lại sequence trùng.

## Lưu ý vận hành

- Mọi tiến trình ROS của robot phải dùng **cùng** `ROS_AUTOMATIC_DISCOVERY_RANGE`. Mở terminal mới để chạy `ros2 topic list` / `ros2 topic echo` thì export cùng giá trị.
- Cần RViz/`ros2` từ laptop qua Wi-Fi: `export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` ở **mọi** terminal (robot stack và `jetson_bridge`) trước khi chạy.
- Chẩn đoán trên Jetson (chỉ đọc): `bash ~/pbl6-web-bridge/jetson_bridge/diag_jetson.sh <IP_LAPTOP> 20`.

## Rollback

Xoá 4 dòng comment + `export ROS_AUTOMATIC_DISCOVERY_RANGE=...` trong hai script, hoặc chạy với `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ./start_web_nav.sh`.
