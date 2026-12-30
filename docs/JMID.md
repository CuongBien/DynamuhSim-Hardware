# JMID · Dự báo chung cho cả nhóm, giữ nguyên từng kịch bản

`social_profile:=jmid`, tự bật kèm `social_lidar_movers` khi nguồn là `fused`. Mặc định của từng nhánh: [CHAY_DEMO.md](CHAY_DEMO.md).
**Thử nghiệm. Mới chạy trong mô phỏng, chưa lái robot thật với người thật.**

**Kết luận:** dự báo chính xác hơn rõ và đủ nhẹ cho Orin Nano, nhưng robot **không** né người tốt hơn `near_far`
khi cả hai được chỉnh ngưỡng cùng cách.

Người bị che khuất vẫn được chờ thêm 2,5 s (`social_memory`), xem [BAO_CAO_MAT_DAU.md](BAO_CAO_MAT_DAU.md).

## Cách hoạt động

Theo ý tưởng của [SICNav-Diffusion](https://arxiv.org/abs/2503.08858) ([mã nguồn](https://github.com/sepsamavi/safe-interactive-crowdnav)).

1. Một mạng khuếch tán sinh 20 kịch bản 4,8 s. Mỗi kịch bản là đường đi của **mọi người cùng lúc**. DDIM 2 bước.
2. `TrackForecast` mang nguyên 20 kịch bản sang C++, không gộp thành trung bình và hiệp phương sai.
3. `SocialGridCritic` tính xác suất xung đột bằng tỉ lệ kịch bản mà robot gặp bất kỳ ai, rồi chấm từng quỹ đạo MPPI theo các kịch bản đó.

Khác bài báo:

| | Bài báo | Ở đây |
|---|---|---|
| Bộ lập kế hoạch | MPC hai tầng | Nav2 MPPI đang dùng |
| Kích thước mạng | 7,08 triệu tham số | 0,42 triệu, một token cho mỗi người |
| Tầm dự báo | 2 s | 4,8 s |
| Dữ liệu | JRDB và mô phỏng | THÖR-MAGNI và ETH/UCY |

Không dùng trọng số của tác giả, xem [NOTICE-JMID.md](../ros2/mecanum_social_grid/model/NOTICE-JMID.md).
Ngưỡng nằm ở `JMID` trong [social.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/social.py).

## Gặp người trong hành lang

Dùng cho cả `jmid` và `jmid_risk`, khi có 1 đến 3 người ở phía trước trong hành lang mà tâm robot có không quá 2,4 m để đi ngang.
Mã nguồn: [lane.hpp](../ros2/mecanum_social_grid/src/lane.hpp), kiểm tra: `test/lane.cpp`.

1. Đo bề rộng trống trên costmap, xét người đi tới từ 6 m và người đứng yên từ 3 m.
2. Chọn bên có nhiều chỗ hơn theo vị trí đang đo được của người, chốt khi còn 4,5 m. Hai bên bằng nhau thì đi bên phải.
3. Đi ngang sang bên đó trước, chỉ tiến nhanh ở mức kịp né. Người dừng ngay trước mặt thì robot đi ngang rồi mới tiến.
4. Không còn khe nào thì chờ ở cách 1,2 m, có khe là đi.
5. Vượt xong thì đi ngang về giữa hành lang, mũi vẫn hướng dọc hành lang. Quay mũi ngay sát tường thì đuôi xe chạm tường của bản đồ và kẹt.
6. YOLO mất người khi quá gần: cho họ đi tiếp với vận tốc không đổi, chỉnh theo vật LiDAR thấy quanh đó (trong 1,8 m, tối đa 20 s).

**Mới đo trong mô phỏng, chưa thử trên robot thật.** Hành lang 1,77 m, 1 đến 2 người, 8 tình huống, camera giả định không nhận ra người gần hơn 1,1 m,
tốc độ của robot thật (tiến 0,30, ngang 0,18 m/s) ở cả hai bản:

| | Lượt tới đích | Lượt chạm người | Khe hở nhỏ nhất (trung vị) | Lệch khỏi người khi còn cách 2 m |
|---|---|---|---|---|
| Trước, `jmid` và `jmid_risk` | 96/96 | 8 | 18 cm | 43 đến 46 cm |
| Sau, cùng kịch bản | 96/96 | 2 | 27 đến 28 cm | 50 đến 53 cm |
| Sau, kịch bản mới | 95/96 | 1 | 27 đến 29 cm | 55 đến 58 cm |

Ba lượt chạm và lượt không tới đều là cảnh hai người dừng lệch hai bên (`two_stop`). 16 cảnh cũ của dự án: 61/64 lượt tới đích, trước là 58/64.
YOLO và bộ ghép cảm biến thật không nằm trong
mô phỏng. Chạy lại: `tools/ablation/world.py`, cảnh `one_*` và `two_*`, `--near 1.1 --sway 0.04`.

Phần này chỉ đề xuất đường đi. MPPI, các critic vật cản và `collision_monitor` vẫn quyết định cuối cùng.
Tắt bằng `corridor_ahead: 0.0` trong `JMID` và `JMID_RISK` ở `social.py`: cách né trở lại như trước 31/12/2026, tốc độ và cách thử lại khi kẹt vẫn là bản mới.

## Nặng nhẹ trên Orin Nano, TensorRT

Riêng mạng, 20 kịch bản, GPU không có việc khác, p95:

| | 1 người | 4 người | 8 người | 12 người |
|---|---|---|---|---|
| Kích thước của bài báo | 7,1 ms | 20,8 ms | 42,2 ms | 66,0 ms |
| Bản này | 1,4 ms | 1,4 ms | 1,8 ms | 1,7 ms |

Cả đường dự báo và lưới khi YOLO chạy 30 Hz trên cùng GPU, p95:

| | 1 người | 4 người | 8 người | 12 người |
|---|---|---|---|---|
| `near_far` | 8,6 ms | 12,6 ms | 16,0 ms | 21,2 ms |
| `jmid` | 9,8 ms | 10,0 ms | 13,5 ms | 17,9 ms |

- Chu kỳ dự báo là 100 ms. YOLO không chậm đi khi `jmid` chạy cùng.
- Node chiếm tối đa 747 MB RAM, `dual` 687 MB.
- MPPI, 12 người, trung vị: 2,9 ms mỗi chu kỳ 50 ms, trước là 2,0 ms.
- TensorRT FP32 lệch CPU tối đa 0,03 mm. Chưa thử FP16.

## Độ chính xác dự báo

Validation THÖR-MAGNI (ngày 170522), 4.228 cửa sổ, cảm biến mô phỏng, sai số vị trí trung bình (cm). Tập test chưa được mở.

| | 0,4 s | 1,2 s | 2,4 s | 3,6 s | 4,8 s |
|---|---|---|---|---|---|
| `dual` | 23 | 56 | 127 | 222 | 330 |
| `near_far` | 23 | 56 | 126 | 213 | 309 |
| `jmid` | 22 | 48 | 101 | 163 | 230 |

Ở 4,8 s so với `dual`: rẽ giảm 40 %, dừng giảm 40 %, đứng yên giảm 29 %, đi thẳng giảm 9 %.
Elip 80 % chỉ chứa vị trí thật 51 đến 70 %, nên mạng vẫn hơi quá tự tin.

## Vòng kín với MPPI

153 tình huống validation, 91 lần sắp va chạm và 54 lần đường trống. Ngưỡng chọn trên 242 tình huống train, validation chạy một lần.
Trong ngoặc là khoảng tin cậy 95 % của mức chênh so với `dual`, tính theo phiên. Trừ `dual`, các bản đều bật `social_lidar_movers`.

| | Va chạm | Không kịp phản ứng | Nhường nhầm |
|---|---|---|---|
| `dual` | 34,0 % | 17,6 % | 85,2 % |
| `near_far` hiện tại | 30,7 % (−9 đến +2) | 3,3 % (−23 đến −7) | 66,7 % (−28 đến −8) |
| `near_far`, chỉnh ngưỡng như `jmid` | 24,2 % (−15 đến −5) | 4,4 % (−22 đến −4) | 37,0 % (−59 đến −36) |
| `jmid` | 24,2 % (−15 đến −5) | 4,4 % (−22 đến −4) | 46,3 % (−50 đến −24) |
| `jmid`, xáo kịch bản giữa mọi người | 24,8 % (−17 đến −2) | 4,4 % (−22 đến −4) | 50,0 % (−46 đến −22) |

- Phần lớn mức cải thiện đến từ ngưỡng xung đột và `proximity_weight` 12 thay cho 2, không phải từ mạng mới.
- `jmid` so với `near_far` đã chỉnh: va chạm bằng nhau (−3 đến +3), nhường nhầm cao hơn 9 điểm (0 đến +18).
- Giữ đúng kịch bản chung thay vì xáo giữa mọi người: chênh nhỏ, chưa đủ chắc chắn.
- `near_far` đã chỉnh dùng `enter_probability` 0,4, `far_enter` 0,4, `accept_probability` 0,25, `proximity_weight` 12.
  Đã đưa vào profile `near_far` ở nhánh `feat/near-far-forecast`, nhánh này vẫn giữ `near_far` cũ để đối chứng.
- Mô phỏng này chỉ chấm phần né người, chưa có costmap LiDAR và `collision_monitor`. Người trong dữ liệu không né robot.
  Đây không phải tỉ lệ va chạm của robot thật, chỉ dùng để so sánh các bản với nhau.

## Chạy

```bash
bash setup_social.sh        # build, gồm engine của jmid
bash start_social_demo.sh --synthetic social_profile:=jmid
bash start_web_nav.sh social_profile:=jmid
```

Train lại, khoảng 26 phút trên GPU của Orin Nano: [train_jmid.py](../ros2/mecanum_social_grid/tools/train_jmid.py).
