# E10: Đánh số phòng khi quét map (Semantic Landmark)

Vừa chạy SLAM vừa đánh dấu số phòng tại vị trí robot đang đứng. Mỗi phòng lưu
`x, y, yaw` trong frame `map` vào một file YAML riêng, độc lập với map SLAM và
Keepout Mask. Khi chạy Navigation, bạn chọn phòng, robot nhận goal Nav2 tương
ứng. Không cần sửa SLAM, Keepout hay E09.

Kết quả trong `~/maps/`:

```
corridor_new.pgm / corridor_new.yaml     # map SLAM
corridor_new_rooms.yaml                  # danh sách phòng (file mới)
corridor_new_keepout.pgm / .yaml         # (tùy chọn) vùng cấm
```

## 0. Build

```bash
cd ~/dynamuhsim_ros2_ws
colcon build --base-paths ~/DynamuhSim-Hardware/ros2 --packages-select dynamuhsim_navigation --symlink-install
source install/setup.bash
```

## 1. Quét map và đánh dấu phòng

Terminal 1: chạy SLAM như bình thường, thêm `rooms_file`:

```bash
mkdir -p ~/maps
ros2 launch dynamuhsim_navigation slam.launch.py rooms_file:=$HOME/maps/corridor_new_rooms.yaml
```

Terminal 2: mở công cụ đánh dấu (giữ mở trong lúc lái):

```bash
ros2 run dynamuhsim_navigation mark_room.py
```

Lái robot tới **trước cửa phòng, quay mặt về phía cửa**, dừng hẳn, rồi gõ số
phòng và Enter:

```
mark_room> 101
[OK ] Marked room 101 at x=2.35 y=1.25 yaw=1.57 (from TF)
```

Vị trí và hướng lấy tự động từ TF `map → base_footprint`. Số phòng hiện ngay
trên RViz (mũi tên cam, nhãn trắng). Mỗi lần đánh dấu, file được lưu lại ngay.
Nếu đánh dấu lại cùng số phòng, tọa độ mới ghi đè tọa độ cũ.

Các lệnh khác trong prompt:

| Lệnh | Tác dụng |
| --- | --- |
| `101` hoặc `mark 101` | Đánh dấu phòng 101 tại vị trí robot |
| `set 104 9.45 1.25 1.57` | Nhập tay x, y, yaw (rad) |
| `del 101` | Xóa phòng |
| `mv 101 101A` | Đổi tên |
| `ls` | Liệt kê |
| `q` | Thoát (node vẫn chạy, file đã lưu) |

Dùng một lần, không mở prompt: `ros2 run dynamuhsim_navigation mark_room.py 101`.

## 2. Lưu map SLAM

Terminal khác, khi SLAM vẫn đang chạy. Tên map phải khớp tên file phòng,
bỏ đuôi `_rooms`:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/corridor_new --ros-args -p save_map_timeout:=10000.0
```

## 3. Kiểm tra và hiệu chỉnh sau loop closure

SLAM có thể nắn lại map sau khi bạn đã đánh dấu, khiến điểm phòng bị lệch.
Tắt SLAM, mở map đã lưu cùng các điểm phòng (không cần robot):

```bash
ros2 launch dynamuhsim_navigation room_edit.launch.py map:=$HOME/maps/corridor_new.yaml
```

Trong RViz, chọn công cụ **Interact** (phím `I`):

- Kéo **đĩa xanh lá** để di chuyển điểm phòng.
- Kéo **vòng xoay** để chỉnh hướng.
- Chuột phải vào điểm, chọn **Xóa phòng này** để xóa.

Mỗi thay đổi được lưu ngay vào `corridor_new_rooms.yaml`. Có thể mở thêm
`mark_room.py` để nhập tay (`set …`). Có thể sửa trực tiếp file YAML.

## 4. (Tùy chọn) Tạo Keepout Mask

Làm như hướng dẫn E08.6E trong [README.md](README.md). Bước này không ảnh
hưởng file phòng.

## 5. Navigation tới phòng

```bash
ros2 launch dynamuhsim_navigation navigation.launch.py \
  map:=$HOME/maps/corridor_new.yaml \
  keepout_mask:=$HOME/maps/corridor_new_keepout.yaml \
  enable_motor_output:=true auto_authorize_nav:=true
```

`rooms_file` mặc định là `auto`: launch tự nạp `corridor_new_rooms.yaml` nằm
cạnh map. Có thể chỉ định file khác bằng `rooms_file:=/path/x_rooms.yaml`, hoặc
dùng `rooms_file:=none` để tắt. Bỏ `keepout_mask` nếu không dùng.

Đặt vị trí ban đầu cho robot (**2D Pose Estimate**) như thường lệ. Sau đó chọn
phòng bằng một trong hai cách sau:

- **RViz:** công cụ **Interact**, click vào đĩa xanh của phòng. Hoặc chuột phải
  vào phòng, chọn **Đi đến phòng này** / **Hủy goal hiện tại**.
- **Terminal:**

  ```bash
  ros2 run dynamuhsim_navigation navigate_to_room.py          # hiện menu chọn phòng
  ros2 run dynamuhsim_navigation navigate_to_room.py 102      # đi thẳng tới phòng 102
  ros2 run dynamuhsim_navigation navigate_to_room.py --list
  ```

  Nhấn `Ctrl+C` trong lúc robot chạy để hủy goal.

Nav2 vẫn lập đường đi, tránh vùng cấm, tránh người và vật cản như pipeline
hiện tại. Công cụ chỉ đổi số phòng thành goal pose.

## Định dạng file phòng

```yaml
map: corridor_new.yaml
frame_id: map
rooms:
  '101': {x: 2.35, y: 1.25, yaw: 1.57}
  '102': {x: 5.8, y: 1.25, yaw: 1.57}
```

Tên phòng gồm 1–32 ký tự: chữ, số, `_`, `-`, `.`. `yaw` tính bằng radian
(0 = trục x của map, 1.57 = quay trái 90°).

## Xử lý sự cố

| Thông báo | Cách xử lý |
| --- | --- |
| `room_marker_node is not running` | Chưa truyền `rooms_file:=` cho `slam.launch.py`. |
| `No TF map -> base_footprint` / `TF ... is old` | SLAM hoặc odometry chưa chạy, hoặc robot chưa có pose. |
| `'mark' needs ... mode:=edit` | Đang ở Navigation (chỉ đọc). Dùng `room_edit.launch.py` để sửa. |
| `Nav2 /navigate_to_pose is not ready` | Đợi Nav2 active và đặt 2D Pose Estimate. |
| Goal được nhận nhưng robot đứng yên | Kiểm tra `enable_motor_output:=true auto_authorize_nav:=true`. |
| `WARNING ... recorded for map 'A' but navigation uses 'B'` | File phòng được quét cho map khác. Kiểm tra lại tọa độ. |

Các topic: `/semantic_map/markers` (MarkerArray), `/semantic_map/rooms`
(JSON, latched), `/semantic_map/command` và `/semantic_map/result`
(dùng bởi `mark_room.py`), `/semantic_map/interactive` (kéo thả/click).
Mã nguồn: `dynamuhsim_control/semantic_map.py`, `scripts/room_marker_node.py`,
`scripts/mark_room.py`, `scripts/navigate_to_room.py`,
`launch/room_edit.launch.py`.
