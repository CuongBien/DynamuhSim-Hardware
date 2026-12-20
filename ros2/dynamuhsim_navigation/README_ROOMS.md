# Điểm phòng trên bản đồ SLAM

Xem [quy trình chạy trên Jetson](../../HUONG_DAN_MAP_NAV2.md). Mỗi bản đồ có một file `<tên_map>_rooms.yaml` bên cạnh file bản đồ. Ví dụ `e2_tang1_01_rooms.yaml` gồm các trường sau.

```yaml
map: e2_tang1_01.yaml
frame_id: map
rooms:
  E2.104: {x: 2.35, y: 1.25, yaw: 1.57}
  E2.105: {x: 5.8, y: 1.25, yaw: 1.57}
```

`x, y` tính bằng mét, `yaw` tính bằng radian. Tên phòng dài 1–32 ký tự, bắt đầu bằng chữ hoặc số, cho phép thêm `_`, `-` và `.`.

| Launch | Tham số `rooms_file` | Chế độ |
|---|---|---|
| `slam.launch.py` | Cần chỉ rõ file để bật tính năng | Ghi và sửa điểm theo TF `map → base_footprint` |
| `room_edit.launch.py` | Tự suy ra từ `map` nếu bỏ trống | Sửa bằng RViz, lưu khi thả chuột |
| `navigation.launch.py` | `auto` tìm cạnh bản đồ, `none` tắt, hoặc đường dẫn cụ thể | Chỉ đọc, chuyển điểm phòng thành goal `NavigateToPose` |

Trong `mark_room.py`, nhập tên để lưu hoặc cập nhật. Lệnh `set E2.104 2.35 1.25 1.57` đặt tọa độ thủ công. Dùng `ls`, `mv`, `del` và `q` để xem, đổi tên, xóa và thoát.

`navigate_to_room.py --list` liệt kê các điểm. Chạy không đối số để chọn từ menu. Trong RViz dùng **Interact** và bấm đĩa xanh để gửi goal, chuột phải để hủy goal đã gửi từ marker.

Khi đổi bản đồ, kiểm tra trường `map` và `frame_id`. Launch từ chối file sai tên bản đồ hoặc sai frame. Sau khi SLAM khép vòng, soát lại vị trí và hướng từng điểm.

## Topic ROS 2

| Topic | Nội dung |
|---|---|
| `/semantic_map/rooms` | JSON danh sách phòng, QoS transient local |
| `/semantic_map/markers` | MarkerArray nhãn và hướng, QoS transient local |
| `/semantic_map/command` và `/semantic_map/result` | Yêu cầu và kết quả của `mark_room.py` |
| `/semantic_map/interactive` | Namespace tương tác với RViz |
