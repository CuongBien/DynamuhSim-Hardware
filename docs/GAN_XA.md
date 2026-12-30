# Dự báo gần để hành động, dự báo xa để lập kế hoạch

`social_profile:=near_far`, tự bật kèm `social_lidar_movers` khi nguồn là `fused`. Mặc định của từng nhánh: [CHAY_DEMO.md](CHAY_DEMO.md).
**Mới chạy trong mô phỏng, chưa lái robot thật với người thật.**

## Cách hoạt động

| | Gần | Xa |
|---|---|---|
| Mạng | Full52, giữ nguyên | Social-STGCNN 8 bước vào, 12 bước ra, train trên THÖR-MAGNI và ETH/UCY |
| Dùng cho | 0 đến 1,2 s | 1,2 đến 4,8 s, nối tiếp từ điểm 1,2 s của Full52 |
| Robot làm gì | Xung đột trong `near_horizon`: xử lý ngay, được phép dừng hẳn | Xung đột xa hơn: chỉ chỉnh kế hoạch, không dừng hẳn |
| Điều kiện | Xác suất xung đột từ `enter_probability` | Xác suất từ `far_enter`, kéo dài `far_confirm` giây, tốc độ không dưới `far_speed` × tốc độ thường |

- Người ở gần luôn được xử lý trước người ở xa, kể cả khi xung đột xa có xác suất cao hơn.
- `/social/decision` ghi `near` hoặc `far` ở trường `hypothesis`, để biết quyết định dựa vào dự báo nào.
- Cách né chỉ được chọn khi xác suất xung đột còn dưới `accept_probability`. `proximity_weight` là mức phạt khi đi gần người.
- Các ngưỡng nằm ở `NEAR_FAR` trong [social.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/social.py).

## Camera và LiDAR

- **Trong vùng nhìn của camera** (±0,50 rad, 0,8 đến 6 m): chỉ YOLO quyết định ai là người.
- **Ngoài vùng đó**: `social_lidar_movers:=true` cho phép LiDAR thêm người. Vật phải di chuyển 0,3 đến 2,2 m/s,
  cách robot tối đa 5 m, bán kính tối đa 0,42 m, và đang ở chỗ mà các lần quét trước là sàn trống.
- Quy tắc nằm ở [movers.py](../ros2/mecanum_social_grid/scripts/movers.py).

## Người bị che khuất

`social_memory:=2.5`, bật sẵn với `near_far`, `jmid` và `jmid_risk`. Người đang đi mà mất dấu vẫn được chờ ở nơi dự báo cuối cùng nói, tối đa 2,5 s.
Trước đây họ biến khỏi kế hoạch sau 0,5 s. `social_memory:=0` trở lại cách cũ. Cách làm và số đo: [BAO_CAO_MAT_DAU.md](BAO_CAO_MAT_DAU.md).

## Kết quả

Tập validation của THÖR-MAGNI (ngày 170522, 10 phiên), cảm biến mô phỏng. Tập test chưa được mở.

**Dự báo**, 4.228 cửa sổ, sai số vị trí trung bình (cm). Tới 1,2 s hai bản giống nhau.

| | 2,4 s | 3,6 s | 4,8 s | Elip 80 % chứa vị trí thật |
|---|---|---|---|---|
| `dual` | 127 | 222 | 330 | 36 đến 51 % |
| `near_far` | 126 | 212 | 308 | 59 đến 72 % |

Theo điều người đó thật sự làm sau đó, ở 4,8 s: rẽ giảm 11 %, dừng giảm 21 %, đi thẳng tăng 14 %.

**Vòng kín**, 153 tình huống có người, 91 lần sắp va chạm và 54 lần đường trống. Ngưỡng chọn trên 242 tình huống train.
Trong ngoặc là khoảng tin cậy 95 % của mức chênh so với `dual`, tính theo phiên.

| | Va chạm | Không kịp phản ứng | Nhường nhầm |
|---|---|---|---|
| `dual` | 34,0 % | 17,6 % | 85,2 % |
| `near_far`, chỉ camera quyết định ai là người | 37,3 % (−1 đến +7) | 19,8 % (0 đến +6) | 66,7 % (−27 đến −9) |
| `near_far` và `social_lidar_movers`, ngưỡng cũ | 30,7 % (−9 đến +2) | 3,3 % (−23 đến −7) | 66,7 % (−28 đến −8) |
| **Như trên, ngưỡng hiện tại** | **24,2 % (−15 đến −5)** | **4,4 % (−22 đến −4)** | **37,0 % (−59 đến −36)** |

- Tách gần và xa giảm nhường nhầm. LiDAR ngoài vùng camera giảm số lần không kịp phản ứng. Nên bật cả hai.
- Ngưỡng hiện tại: `enter_probability` và `far_enter` 0,4 (trước 0,2 và 0,3), `accept_probability` 0,25 (trước 0,15),
  `proximity_weight` 12 (trước 2). So với ngưỡng cũ: va chạm giảm 6,5 điểm (3 đến 10), nhường nhầm giảm 30 điểm (23 đến 35).
- `dual` giữ nguyên ngưỡng của nó.

**"Va chạm" ở đây là gì.** Mô phỏng chấm riêng phần né người: có MPPI và dự báo, costmap để trống, không có `collision_monitor`.
Tính là va chạm khi người (vòng tròn bán kính 0,30 m) chạm robot lúc robot còn chạy từ 0,05 m/s. Người đi theo
đường đã ghi và không né robot. Đây không phải tỉ lệ va chạm của robot thật.

Thử thêm costmap LiDAR và `collision_monitor` với thông số của robot vào mô phỏng, tỉ lệ vẫn 24,2 %:

- Cả 37 ca đều là người tiến vào nhanh hơn robot, trung vị 1,4 m/s so với 0,3 m/s. Không có ca nào robot là bên lao vào người.
- 89 đến 92 % số ca vẫn chạm dù robot đứng yên từ 1 giây trước đó. Khoảng 40 % người đến từ bên hông hoặc phía sau.
- Với người **đứng yên**, hai lớp LiDAR hoạt động đúng: robot vòng qua hoặc dừng, không chạm.
- `collision_monitor` chỉ nhìn trước 0,35 s và coi điểm LiDAR là đứng yên. Trong 0,35 s một người đi được khoảng 0,5 m.

**Tốc độ** hai mạng và lưới trên GPU, p95: 1 người 3,1 ms, 4 người 4,8 ms, 12 người 5,6 ms. `dual` bằng như vậy.

## Giới hạn

- Trên bag thật khi robot chạy, bộ lọc LiDAR giảm vật bị nhầm là đang di chuyển từ 112 xuống 10 ID trong khoảng 22 phút.
  Nó cũng chỉ giữ 5/11 ID là người thật ở phần đối chiếu với camera. Số nhầm còn lại chủ yếu là lan can và cột.
- LiDAR chỉ thêm người đang đi. Người đứng yên ngoài vùng camera vẫn chỉ là vật cản trên costmap.
- Một chỗ có người qua lại liên tục có thể bị coi là nền trong 15 giây.

## Web và terminal cùng một chế độ

Lệnh web (`start_web_nav.sh`) và lệnh terminal (`start_social_demo.sh`) lấy chế độ AI từ một chỗ là
[social_env.sh](../social_env.sh). Khi khởi động, cả hai in cùng một dòng `AI: mode=... source=... profile=...`.

| | Trước | Bây giờ |
|---|---|---|
| Nguồn thấy người | Web: LiDAR + camera. Terminal: chỉ camera | Cả hai: LiDAR + camera (`fused`) |
| Dự báo vẽ trên web | Tới 2,4 s, RViz vẽ tới 4,8 s | Cả hai tới 4,8 s |
| Workspace | Mỗi script tự chọn, có thể chạy node của nhánh khác | Bản build mới nhất của đúng thư mục mã này, sai thì báo lỗi |

- **Đổi chế độ cho cả hai:** sửa `SOCIAL_DEFAULT_PROFILE` trong `social_env.sh`, hoặc
  `export DYNAMUHSIM_SOCIAL_PROFILE=near_far` trước khi chạy.
- **Xem RViz qua RustDesk khi chạy bằng web:** thêm `rviz:=true` vào lệnh web.
- **Kiểm tra chế độ đang chạy thật:** `bash v4.sh ai`, dùng được cho cả web và terminal.

Vẫn khác nhau có chủ ý: `nav` bật lớp kiểm tra mặt sàn và vật cản bằng camera depth, `web` thì không. Khi chạy bằng
web phải tránh cầu thang và mép sàn.

## Chạy

```bash
DYNAMUHSIM_WS=~/dynamuhsim_near_far_ws bash setup_social.sh   # build một lần, gồm engine của mạng xa
bash v4.sh web TEN_BAN_DO social_profile:=near_far rviz:=true     # điều khiển từ web, RViz trên màn hình Jetson
bash v4.sh nav TEN_BAN_DO social_profile:=near_far                # hoặc gửi đích trong RViz
```

Train lại mạng xa: [train_far.py](../ros2/mecanum_social_grid/tools/train_far.py).
