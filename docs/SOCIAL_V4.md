# V4 · Tránh người theo xác suất, dùng cả 5 kênh của Social-STGCNN

V4 là mặc định: `social_mode:=mppi social_profile:=dual social_planning:=predictive`.
`social_profile:=near_far` tách dự báo gần và xa, xem [GAN_XA.md](GAN_XA.md).
`social_profile:=jmid` dự báo chung cho cả nhóm, xem [JMID.md](JMID.md).
`social_profile:=jmid_risk` dùng cùng mạng, xét thêm mức nguy hiểm của từng kịch bản và tự thoát khi mắc kẹt, xem [JMID_RISK.md](JMID_RISK.md).
`social_profile:=full52` chạy lại [V3](SOCIAL_V3.md) để đối chứng.
**V4 mới chạy trong mô phỏng, chưa lái robot thật với người thật.**

## Khác V3 ở đâu

| | V3 | V4 |
|---|---|---|
| Kênh mạng được dùng | 2 (x, y trung bình) | 5 (x, y, σx, σy, ρ) |
| Tầm dự báo | 1,2 s, sau đó ngoại suy vận tốc | 1,2 s bằng Full52, tới 4,8 s bằng checkpoint ETH của tác giả trộn với vận tốc |
| Vùng tránh | Tròn, cố định σ = 0,45 m | Elip, rộng theo độ bất định và hướng đi của từng người |
| Quyết định | Khoảng cách hình học | Xác suất người vào vùng 0,65 m và xác suất người sang trái hay phải |

## Cách hoạt động

1. [stgcnn_core.py](../ros2/mecanum_social_grid/scripts/stgcnn_core.py) chạy hai mạng ONNX đã biên dịch
   sang TensorRT. Mỗi người có một đường trung bình và ma trận hiệp phương sai mỗi 0,1 s tới 4,8 s.
   Trọng số mạng so với vận tốc tăng từ 0,05 đến 0,40 khi người đi thẳng, từ 0,14 đến 0,42 khi đang rẽ.
2. Độ bất định thô của mạng quá tự tin nên được nhân hệ số hiệu chỉnh trên 5 cảnh ETH/UCY bằng
   [calibrate_dual.py](../ros2/mecanum_social_grid/tools/calibrate_dual.py).
3. [raster.cu](../ros2/mecanum_social_grid/src/raster.cu) vẽ lưới chi phí trên GPU. Dự báo chắc chắn
   thành vùng hẹp và cao, dự báo mơ hồ thành vùng rộng và thấp.
4. [social_v4.hpp](../ros2/mecanum_social_grid/src/social_v4.hpp) chọn hành vi cho critic của MPPI:
   - Người rẽ sang một bên thì robot sang **bên đối diện của lối đi**. Khi đứng đối diện, người bước
     sang trái của họ là sang phải của robot, nên robot sang trái của nó.
   - Người đi bộ tới mà chưa lộ ý định thì robot đi chậm và chỉ nghiêng 0,10 m. Nó chọn bên khi xác suất
     vượt 85 %, hoặc khi còn dưới 1,5 s. Chưa rõ thì đi bên phải.
   - Đã chọn bên thì chỉ đổi khi có bằng chứng trên 85 % kéo dài 0,15 s.

## V4+ · Dữ liệu đo thật từ bộ hợp nhất

V4+ giữ nguyên mạng, hệ số hiệu chỉnh và bộ né của V4, chỉ đổi dữ liệu đưa vào khi `social_source:=fused`:

| | V4 | V4+ |
|---|---|---|
| ID và thời điểm | Chỉ lấy XY rồi tự ghép ID lại, coi vị trí bộ hợp nhất ngoại suy là phép đo | ID của bộ hợp nhất, mỗi mẫu đặt đúng thời điểm LiDAR hoặc camera đo |
| Lịch sử 2,8 s cho mạng ETH | Kết thúc ở vị trí ngoại suy | Kết thúc ở phép đo thật cuối cùng |
| Người chưa đủ 0,7 s lịch sử | Đứng yên trên lưới, bộ né không thấy | Đi thẳng theo vận tốc của bộ hợp nhất, có trong `forecasts` |

Hiệp phương sai của người mới bằng hiệp phương sai V4 cấp cho người đã được theo dõi đủ và đi cùng vận tốc, **cộng**
hiệp phương sai vị trí và vận tốc của bộ hợp nhất. Người mới có độ lệch vận tốc trên `social_warm_start_std`
(0,35 m/s) vẫn chỉ nằm trên lưới như V4.

Với `social_source:=yolo_rgbd`, V4+ chỉ đổi một điểm: tracker dùng nhiễu đo tăng theo khoảng cách thay cho 5 cm cố định của V4.
Hai bag camera có người thật (`school_corridor_roundtrip`, `e086a_semi_outdoor_20261206_100857`, phát lại 25/12/2026) cho thấy
cách này đứt ID 4/3250 lần, so với 21/3250 của 5 cm; phần chênh gần như chỉ ở trên 6 m. Số ID phủ hai người và sai số dự báo bằng nhau.

V4+ là mặc định. Chạy lại đúng V4 bằng:

```bash
bash start_web_nav.sh social_fused_ids:=false social_warm_start:=false
```

**Ngoài phép đo ID ở trên, V4+ chưa được đo, kể cả trong mô phỏng.** Các bảng dưới đây là của V4.

## Xem robot đang hiểu gì

```bash
ros2 topic echo /social/decision
```

`person_left_probability` là xác suất người sẽ ở bên trái robot, `conflict_probability` là xác suất người
vào vùng 0,65 m, `action` là LEFT, RIGHT, YIELD, STOP hoặc KEEP. RViz vẽ elip bất định 50 %, đường ý định
màu tím tới 4,8 s và nhãn `person will be on robot's LEFT/RIGHT (xx%)`.

## Kết quả đo

**Vòng kín với MPPI Nav2 thật, tracker thật và mạng thật, người mô phỏng.** 6 seed không dùng khi chỉnh
tham số (21 tới 26). "Đúng bên" nghĩa là lúc hai bên gần nhau nhất, robot lệch hơn 5 cm về phía đối diện.

| Cảnh | V3 đúng bên | V4 đúng bên | V3 khoảng cách tâm TB / nhỏ nhất | V4 khoảng cách tâm TB / nhỏ nhất |
|---|---|---|---|---|
| Đứng đối diện 2 m, bước sang trái của robot | 6/6 | 6/6 | 0,90 / 0,89 m | 0,92 / 0,90 m |
| Đứng đối diện 2 m, bước sang phải của robot | 5/6 | 6/6 | 0,86 / 0,86 m | 0,89 / 0,88 m |
| Đi tới, né sang trái của robot | 2/6 | 6/6 | 0,74 / 0,52 m | 0,87 / 0,72 m |
| Đi tới, né sang phải của robot | 4/6 | 4/6 | 0,70 / 0,47 m | 0,71 / 0,58 m |
| Đi thẳng vào robot | - | - | 0,73 / 0,66 m | **0,58 / 0,52 m, kém hơn** |
| Đi cắt ngang, đúng bên là vòng sau lưng người | 6/6 | **4/6, kém hơn** | 0,79 / 0,75 m | 0,85 / 0,75 m |

p95 mỗi chu kỳ MPPI: V3 tới 15 ms, V4 tới 18 ms, giới hạn 50 ms ở 20 Hz.

**Tốc độ hai mạng và lưới, p95:** 1 người 4,0 ms, 4 người 5,7 ms, 12 người 10,8 ms trên GPU. CPU mất
8,4, 21,7 và 52,5 ms. GPU và CPU lệch dưới 1e-5 m ở đường đi và tối đa 1/100 ở chi phí lưới.

**Độ chính xác dự báo**, mỗi cảnh dùng checkpoint chưa từng thấy cảnh đó. Sai số trung bình tại 3,6 s:

| | eth | hotel | univ | zara1 | zara2 | Trung bình | Người rẽ trên 30° |
|---|---|---|---|---|---|---|---|
| Vận tốc không đổi | 1,87 | **0,77** | 0,97 | 0,64 | 0,87 | **1,02** | 2,41 |
| V4 | **1,65** | 1,22 | **0,96** | **0,61** | **0,84** | 1,06 | **2,24** |

Elip 80 % chứa trung bình 78 % vị trí thật, nhưng dao động lớn giữa các cảnh (43 % ở eth, 98 % ở hotel).

## Giới hạn

- Người bất ngờ rẽ từ bên cạnh vào ngay trước robot: cả V3 và V4 đều thường tới gần hơn 0,35 m trong mô phỏng
  quyết định (58 % và 67 % số lần). Cần giảm tốc độ và lớp dừng khẩn cấp cho trường hợp này.
- Khi người đi thẳng vào robot, V4 chừa ít chỗ hơn V3, vì nó chờ xem người chọn bên nào. Robot chỉ đi ngang
  được 0,25 m/s. Tăng `patience` trong `social_v4.hpp` để né sớm hơn, đổi lại dễ chọn sai bên hơn.
- Xét trung bình 5 cảnh, V4 dự báo không tốt hơn vận tốc không đổi. Phần lợi nằm ở người đang rẽ và ở chỗ
  biết mình không chắc.
- Mô phỏng chưa có vùng khuất camera, trượt bánh và độ trễ motor.

## Chạy lại các phép đo

```bash
source "$DYNAMUHSIM_WS/install/setup.bash"
PY=~/.local/share/dynamuhsim/stgcnn-venv/bin/python
cmake --build "$DYNAMUHSIM_WS/build/mecanum_social_grid" --target social_loop -j3
ROS_DOMAIN_ID=112 $PY ros2/mecanum_social_grid/test/check_social_loop.py \
  "$DYNAMUHSIM_WS/build/mecanum_social_grid/social_loop" --modes v3,v4 --seed 21
$PY ros2/mecanum_social_grid/scripts/stgcnn_node.py --self-test dual
```
