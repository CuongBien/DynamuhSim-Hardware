# V3 · Full52 và nhường đường sớm trong MPPI

V3 dùng `social_mode:=mppi social_profile:=full52 social_planning:=predictive`.
Mặc định hiện nay là [V4](SOCIAL_V4.md), V3 giữ lại để đối chứng. Cả hai dùng `social_weight:=8.0`. Thêm
`social_planning:=grid` để dùng cách chấm cũ. ETH chỉ dùng được với `grid`. Launch từ chối kết hợp V3 với ETH, shadow hoặc off. Demo tổng hợp
`--synthetic` chỉ chạy dự báo, nên không dùng để kiểm tra quyết định của MPPI.

## Cài và đối chiếu

Dừng phiên điều hướng cũ. Đồng bộ mã trên các máy ROS vì `TimedGrid` đã đổi
kiểu dữ liệu. Dùng cùng workspace khi build và khi chạy cả web lẫn demo.

```bash
export DYNAMUHSIM_WS="$HOME/dynamuhsim_ros2_ws"
bash setup_social.sh
source "$DYNAMUHSIM_WS/install/setup.bash"

# Kiểm tra tham số mà không khởi động node
bash start_social_demo.sh --dry-run social_mode:=mppi social_planning:=predictive

# Camera thật, giữ motor tắt. Cần goal hoạt động để MPPI chấm quỹ đạo
bash start_social_demo.sh social_mode:=mppi social_profile:=full52 social_planning:=predictive
```

Ở terminal khác đã source cùng workspace, xem quyết định bằng
`ros2 topic echo /social/decision`. Đối chiếu với `/social/tracks`,
`/optimal_trajectory` và `/cmd_vel_smoothed`. Khi Nav2 chưa chạy FollowPath,
critic không được gọi và RViz có thể hiện `waiting for MPPI`.

Sau khi kiểm tra cảm biến, TF, dừng khẩn cấp và khoảng trống trên đường thử,
dừng phiên trước rồi chọn **một** lệnh dưới đây. `--navigate` bật đầu ra motor.
Thử với vật mô phỏng trước, giữ người ngoài vùng chuyển động. Dùng
`map:=/đường/dẫn/map.yaml` nếu không có bản đồ mặc định.

```bash
# V1 đối chứng
bash start_social_demo.sh --navigate drive_mode:=diff_drive social_profile:=full52 social_planning:=grid
# V3
bash start_social_demo.sh --navigate drive_mode:=diff_drive social_profile:=full52 social_planning:=predictive
# V3 có thể chọn sang trái hoặc phải
bash start_social_demo.sh --navigate drive_mode:=mecanum social_profile:=full52 social_planning:=predictive
```

Với Website, đặt cùng `DYNAMUHSIM_WS` rồi dùng
`bash start_web_nav.sh rviz:=true`. Script này mặc định chọn `social_mode:=mppi`,
`social_source:=fused` và V4. Thêm `social_profile:=full52` để chạy V3. `social_mode:=off` để chạy nền.
Web giữ chuỗi điều khiển riêng của dự án. Kiểm tra cấu hình bảo vệ của phiên
web vì mặc định các lớp depth và traversability khác demo độc lập.

## Cách V3 chọn hành vi

1. [Tracker](../ros2/mecanum_social_grid/scripts/tracking.py) ước lượng vận tốc
   XY trong odom bằng hồi quy trên 0,7 s. Khi vận tốc hai đoạn lệch trên
   0,30 m/s, dùng 0,4 s cuối. ID chưa đủ 8 mẫu chỉ tham gia lưới hiện tại.
   Khi bộ nhận diện sót người đã đủ lịch sử, tracker ngoại suy vị trí tối đa 0,5 s
   và giữ nguyên ID. Trường `coasting` trong `/social/tracks` đếm các ID này.
   [Node dự báo](../ros2/mecanum_social_grid/scripts/stgcnn_node.py) ghép
   vận tốc và đường Full52 đã xử lý đứng yên vào chính bản tin lưới.
2. [Bộ lập kế hoạch](../ros2/mecanum_social_grid/src/predictive.hpp) bù tuổi
   ảnh. Full52 cung cấp tối đa 1,2 s từ lúc chụp. Giả thuyết vận tốc không đổi
   kéo dài đến 3,5 s từ lúc chấm. Đường màu xanh nhạt trên RViz minh họa
   hướng vận tốc trong 3,5 s từ ảnh, đường cam là đầu ra Full52.
3. Robot được mô phỏng theo đoạn tuyến cục bộ đã chuyển sang odom, bắt đầu ở
   pose và vận tốc của MPPI. Với `open_loop: true`, tốc độ MPPI có thể khác
   vận tốc đo thực tế. Mô phỏng dừng tại cuối đoạn tuyến có sẵn.
4. Trên tuyến đi tiếp, tìm khoảng cách tâm gần nhất (DCPA), thời điểm đạt
   khoảng cách đó (TCPA) và lần đầu đi vào ngưỡng 0,65 m (TTC). Các mốc
   tính từ hiện tại. Khoảng cách được nội suy trên từng đoạn 0,1 s. Thông số
   thuộc người và giả thuyết gần nhất. Giá trị -1 chỉ mốc không có dữ liệu.
5. Khi có nguy cơ, thử các tốc độ giảm dần, ưu tiên mức nhanh nhất còn
   giữ khoảng cách dự kiến 0,73 m với mọi giả thuyết. Gia tốc tham chiếu
   có độ lớn 0,30 m/s². Nếu cần gần dừng, Omni mới xét né ngang
   0,30, 0,50 rồi 0,80 m so với tuyến, qua kiểm tra footprint và costmap, bắt
   đầu từ bên xe đang lệch sẵn. Người đứng yên (dưới 0,15 m/s) không tự rời tuyến
   nên xe không chờ: nếu không đủ chỗ giữ 0,73 m, xe đi chậm qua ở khoảng cách
   tâm từ 0,45 m (`passing_separation`). DiffDrive chỉ làm được khi tuyến toàn
   cục đã vòng qua người. Người đang đi luôn được giữ khoảng cách đầy đủ.
   Có vùng trễ 0,08 m và thời gian giữ 0,35 s cho cùng ID. Mất dữ liệu
   hoặc đổi ID sẽ bỏ trạng thái cũ.
6. [SocialGridCritic](../ros2/mecanum_social_grid/src/critic.cpp) giữ chi phí
   lưới trung bình. Trong xung đột, cộng đỉnh lưới, rủi ro tiếp cận, phần
   vượt tiến độ nhường đường, lệch ngang khi né và phạt phanh gấp khi còn xa.
   Sau cửa sổ MPPI 1,75 s, ước tính vị trí ứng viên bằng cách giữ độ lệch cuối
   so với quỹ đạo tham chiếu. Ảnh hưởng của ngoại suy vận tốc giảm theo thời gian.
   Các critic bám tuyến, kiểm tra vật cản, giới hạn truyền động và Collision
   Monitor vẫn hoạt động. Không thay đổi tuyến toàn cục hay phát lệnh motor riêng.

## Đọc kết quả

| Trường trên /social/decision | Ý nghĩa |
|---|---|
| KEEP | Chỉ chấm lưới như cũ khi không có xung đột |
| YIELD, STOP | Ưu tiên nhường đường hoặc dừng |
| LEFT, RIGHT | Ưu tiên né theo bên trái hoặc phải của tuyến |
| GRID | Có lưới nhưng chưa có giả thuyết hợp lệ |
| BASE | Thiếu lưới hợp lệ, sai thời gian hoặc cũ quá 600 ms. Chỉ còn các critic nền |
| hypothesis, track_id | full52 hoặc velocity và ID cần theo dõi |
| target_speed_mps, lateral_offset_m | Tham chiếu mềm, chỉ có ý nghĩa khi có kế hoạch |
| weighted_spread | Chênh lệch chi phí social cao nhất và thấp nhất giữa các ứng viên |

`STOP` là ưu tiên mềm. MPPI có thể chọn vận tốc khác. `social_weight:=0`
tắt toàn bộ đóng góp social. Các ngưỡng trên là giá trị khởi đầu để thử,
không bảo đảm khoảng cách thực. Sai ID, nhiễu depth, người đổi hướng lần nữa,
tuyến bị cắt ngắn hoặc tốc độ robot khác lệnh có thể làm nhường sai. Theo dõi
cả tình trạng giảm tốc quá mạnh và thời gian tăng tốc lại.

## Kiểm thử MPPI không cần robot

Sau khi build với BUILD_TESTING, chọn một miền ROS trống khác 0. Chạy từ thư
mục gốc, đã source workspace và khai báo DYNAMUHSIM_WS như trên.

```bash
cmake --build "$DYNAMUHSIM_WS/build/mecanum_social_grid" --target optimizer_probe -j1
ROS_DOMAIN_ID=112 "${DYNAMUHSIM_SOCIAL_VENV:-$HOME/.local/share/dynamuhsim/stgcnn-venv}/bin/python" \
  ros2/mecanum_social_grid/test/check_optimizer.py \
  "$DYNAMUHSIM_WS/build/mecanum_social_grid/optimizer_probe"
```

Bài thử dùng ONNX Full52 và Nav2 Jazzy MPPI thật, bản đồ trống, vị trí người
tổng hợp, không khởi động driver hoặc phát cmd_vel. `RESULT` ghi tốc độ trước
và sau khi đưa lưới vào ở một cảnh cố định. `MOVING` tích phân lệnh 20 Hz
trong 5,5 s sau cú rẽ từ +X sang +Y, ghi lần đầu tốc độ dưới 0,35 m/s
(-1 nếu không giảm), khoảng cách tâm nhỏ nhất, tốc độ thấp nhất và cuối cùng.
Chưa mô phỏng vùng nhìn camera, trượt bánh, bộ làm mượt vận tốc hay độ trễ motor.
