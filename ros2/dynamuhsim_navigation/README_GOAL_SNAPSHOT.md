# Ảnh khi tới đích · Giao tiếp với web server

Xem [quy trình chạy trên Jetson](../../HUONG_DAN_MAP_NAV2.md) và [cấu hình node](config/goal_snapshot.yaml).

- `use_goal_snapshot:=true` bật node. `snapshot_upload_url` là URL backend gồm cả `/api/robot/room-captures`.
- Node theo dõi `/navigate_to_pose/_action/status`. Mỗi UUID mới chuyển sang `SUCCEEDED` kích hoạt một lần chụp sau `settle_s`. Goal đã kết thúc trước khi mở node, goal hủy và goal lỗi được bỏ qua.
- Mỗi lần chụp, node tìm đúng tên V4L2 `Wed Camera: Wed Camera`, bỏ luồng metadata, lấy một ảnh JPEG và đóng webcam. Node không bật D435i hay đọc topic ảnh của D435i. Nếu webcam thiếu, bận, trùng tên hoặc hết thời gian chờ, node báo `failed`. Cắm lại trước lần chụp kế tiếp.
- `/goal_snapshot_node/capture` (`std_srvs/srv/Trigger`) dùng để thử thủ công. Theo dõi `/goal_snapshot/events` để biết kết quả gửi.

## HTTP

`POST` dạng multipart với trường `image` là `capture.jpg` và `metadata` là JSON UTF-8. Header `Authorization: Bearer <token>` dùng token ở `~/.dynamuhsim/room_capture.token` hoặc biến `PBL6_ROOM_CAPTURE_TOKEN`. Header `Idempotency-Key` trùng `capture_id`.

```json
{
  "schema_version": 1,
  "capture_id": "31293fc4e29b4691972432a4af332254",
  "trigger": "nav_goal_succeeded",
  "goal_id": "31293fc4e29b4691972432a4af332254",
  "robot_name": "PBL6-01",
  "captured_at": "2026-12-20T06:39:44.295Z",
  "goal_succeeded_at": "2026-12-20T06:39:43.163Z",
  "image": {"width": 640, "height": 480, "encoding": "jpeg", "frame_id": "room_webcam"},
  "robot_pose": {"frame_id": "map", "x": 2.0, "y": 2.25, "yaw": 1.5708},
  "map": "e2_tang1_01.yaml",
  "expected_room": {"name": "E2.104", "distance_m": 0.05}
}
```

`expected_room` gợi ý phòng gần nhất trong bán kính 1 m, hoặc `null`. Web server chạy OCR. Ảnh thử có `trigger=manual`, `goal_id=null` và mã riêng `manual-<hex>`.

Ảnh và JSON được lưu vào `~/.dynamuhsim/room_captures/pending/` trước khi gửi.

| Phản hồi | Xử lý |
|---|---|
| 2xx hoặc 409 | Đã nhận hoặc đã có mã ảnh. Xóa bản chờ, báo `uploaded`. |
| Mất mạng, 408, 425, 429, 5xx | Tối đa ba lần mỗi lượt. Gửi lại cùng JPEG và mã ảnh sau 30 giây hoặc khi mở lại node. |
| 4xx khác | Chuyển sang `failed/` và báo lỗi. Kiểm tra token, IP và API. |
| Thiếu URL hoặc token | Giữ trong `pending/`. Khởi động lại với cấu hình đúng. |
