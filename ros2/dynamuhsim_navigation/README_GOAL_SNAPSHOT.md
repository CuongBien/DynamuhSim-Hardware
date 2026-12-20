# Đến goal → chụp 1 ảnh → gửi lên web server

Khi một goal Nav2 thành công, `goal_snapshot_node.py` đợi robot đứng yên
1 giây, chụp **một** ảnh RGB từ D435i và gửi lên web server. Việc nhận diện số
phòng do web server làm. Jetson không chạy OCR.

Node theo dõi `/navigate_to_pose/_action/status`, nên áp dụng cho goal từ mọi
nguồn: website, RViz, click phòng (E10), `navigate_to_room.py`.

## 1. Token (một lần)

Token phải trùng với `PBL6_ROOM_CAPTURE_TOKEN` của web server, dài ít nhất
32 ký tự. Token không được truyền qua tham số ROS:

```bash
mkdir -p ~/.dynamuhsim
python3 -c "import secrets; print(secrets.token_urlsafe(32))" > ~/.dynamuhsim/room_capture.token
chmod 600 ~/.dynamuhsim/room_capture.token
cat ~/.dynamuhsim/room_capture.token   # copy giá trị này sang .env của web server
```

Hoặc dùng biến môi trường `export PBL6_ROOM_CAPTURE_TOKEN=...` trước khi launch.

## 2. Chạy

```bash
ros2 launch dynamuhsim_navigation navigation.launch.py \
  map:=$HOME/maps/corridor_new.yaml \
  use_goal_snapshot:=true \
  snapshot_upload_url:=http://<IP_LAN_PC>:8000/api/robot/room-captures
```

Với script website, thêm hai tham số trên vào cuối lệnh:
`./start_web_nav.sh <map.yaml> use_goal_snapshot:=true snapshot_upload_url:=http://...`

`use_goal_snapshot:=true` tự bật camera. Log mẫu:

```
Nav2 goal 31293fc4 succeeded: capturing in 1.0s
Uploaded capture 31293fc4e29b4691 near E2.104 (96 KiB, HTTP 202)
```

Thử không cần chạy Nav2:

```bash
ros2 service call /goal_snapshot_node/capture std_srvs/srv/Trigger
ros2 topic echo /goal_snapshot/events      # uploaded | queued | failed
```

## 3. Dữ liệu gửi đi

`POST <snapshot_upload_url>`, `multipart/form-data`, header
`Authorization: Bearer <token>` và `Idempotency-Key: <capture_id>`.

- `image`: `capture.jpg` (JPEG, độ phân giải gốc của camera, chất lượng 92)
- `metadata`: JSON

```json
{
  "schema_version": 1,
  "capture_id": "31293fc4e29b4691972432a4af332254",
  "trigger": "nav_goal_succeeded",
  "goal_id": "31293fc4e29b4691972432a4af332254",
  "robot_name": "PBL6-01",
  "captured_at": "2026-12-20T06:39:44.295Z",
  "goal_succeeded_at": "2026-12-20T06:39:43.163Z",
  "image": {"width": 640, "height": 480, "encoding": "jpeg", "frame_id": "camera_color_optical_frame"},
  "robot_pose": {"frame_id": "map", "x": 2.0, "y": 2.25, "yaw": 1.5708},
  "map": "corridor_new.yaml",
  "expected_room": {"name": "E2.104", "distance_m": 0.05}
}
```

- `goal_id`: UUID của goal Nav2, dạng 32 ký tự hex. Trùng với `goalId`
  trong thông báo `GOAL_REACHED` của website.
- `trigger` = `manual` khi chụp qua service. Khi đó `goal_id` là `null`, còn
  `capture_id` có dạng `manual-<hex>`.
- `expected_room`: phòng E10 đã đánh dấu gần robot nhất (≤ 1 m), hoặc `null`.
  Đây chỉ là gợi ý, không phải kết quả nhận diện.

Phản hồi 2xx hoặc 409 (đã có) nghĩa là thành công. Gặp 408, 429, 5xx hoặc lỗi
mạng, node thử lại 3 lần, sau đó lưu vào `~/.dynamuhsim/room_captures/pending/`
và gửi lại mỗi 30 s, kể cả sau khi khởi động lại. Các lỗi 4xx khác chuyển
ảnh sang `failed/`.

Các tham số khác nằm trong `config/goal_snapshot.yaml` (`settle_s`, `jpeg_quality`,
`room_match_m`, `retry_interval_s`, …).

## Xử lý sự cố

| Log | Cách xử lý |
| --- | --- |
| `No upload token ...` | Tạo file token (mục 1). Trong lúc chưa có token, ảnh vẫn được lưu vào outbox. |
| `no camera frame newer than goal success` | Camera chưa chạy. Kiểm tra `ros2 topic hz /camera/camera/color/image_raw`. |
| `Upload ... failed ([Errno 111] Connection refused)` | Web server chưa mở cổng cho LAN, hoặc sai IP/port. Ảnh nằm trong outbox, sẽ được gửi lại. |
| `Server refused capture ...: HTTP 401` | Token hai bên không khớp. |
