# JMID xét rủi ro · 20 kịch bản đi sâu vào MPPI

`social_profile:=jmid_risk`. Vẫn mạng [JMID](JMID.md) 420.106 tham số, không train lại. Mặc định của từng nhánh: [CHAY_DEMO.md](CHAY_DEMO.md).
**Thử nghiệm. Mới chạy trong mô phỏng, chưa lái robot thật với người thật.**

**Kết luận**

- **Tốt hơn:** độ bất định của dự báo sát thực tế hơn hẳn. Gặp đoàn 12 người cắt ngang, robot dừng ngoài luồng người thay vì chen vào.
- **Không tốt hơn:** né từng người. Trên ngày validation, va chạm ngang `jmid` và `near_far`, còn nhường nhầm nhiều hơn và đi chậm hơn.
- **Kém hơn `jmid` ở nơi thoáng:** trên cảnh công khai ETH, chạm người 38 so với 30 trên 98 chuyến ([DO_TREN_ETH.md](DO_TREN_ETH.md)). Trong phòng của THÖR-MAGNI thì chưa phân biệt được, 73 so với 69 trên 134, nhưng chậm hơn 1,8 giây ([DO_TREN_THOR_MAGNI.md](DO_TREN_THOR_MAGNI.md)). Ở góc khuất thì tốt hơn: 13 so với 23 trên 40.
- **An toàn nhưng chưa thấy lợi:** thoát mắc kẹt.
- **Đủ nhanh:** chu kỳ MPPI lâu nhất 27 ms với 12 người, giới hạn là 50 ms.

Lái hằng ngày thì `near_far` đã chỉnh vẫn hợp hơn. Dùng `jmid_risk` để thử nghiệm và ở nơi hay có đoàn người cắt ngang.

## Khác `jmid` ở đâu

| | `jmid` | `jmid_risk` |
|---|---|---|
| Một kịch bản xấu nặng bao nhiêu | Có gặp người hay không | Mức nguy hiểm: chạm hay chỉ lướt qua, tốc độ hai bên áp vào nhau, robot đang chạy hay đứng |
| Gộp 20 kịch bản | Đếm tỉ lệ | 1,5 s đầu lấy trung bình 25 % kịch bản xấu nhất (CVaR), phần xa lấy trung bình tất cả |
| Dự báo xa | Ngưỡng riêng | Hỏi thêm: nếu chờ nhìn rõ hơn, mỗi kịch bản còn lối tránh không? Còn thì chưa cần né sớm |
| Độ bất định quanh mỗi kịch bản | 0,05 m + 0,06 m/s | 0,066 m + 0,143 m/s, đo trên dữ liệu |
| Nhóm người | Từng người | Đi hay đứng cùng nhau thì không chen vào giữa |
| Mắc kẹt | Chờ Nav2 hồi phục | Tự tìm lối thoát đã kiểm tra an toàn |
| Đám đông | Tìm khe để lách | Dừng hoặc nép ngoài luồng người, chờ qua hết rồi đi |

"Dự báo gần" và "dự báo xa" ở đây là hai đoạn thời gian của cùng mạng JMID, không phải hai mạng của `near_far`.

Dựa trên: [SICNav-Diffusion](https://arxiv.org/abs/2503.08858) cho dự báo chung,
[DRA-MPPI](https://arxiv.org/abs/2506.21205) cho MPPI xét rủi ro,
[RACP](https://arxiv.org/html/2402.17387v2) và [Branch MPC với CVaR](https://arxiv.org/pdf/2109.05128) cho kế hoạch dự phòng.
Sơ đồ, công thức và trọng số: [SO_DO_JMID.md](SO_DO_JMID.md).
Mã viết riêng cho robot này: [risk.hpp](../ros2/mecanum_social_grid/src/risk.hpp),
[escape.hpp](../ros2/mecanum_social_grid/src/escape.hpp), [courtesy.hpp](../ros2/mecanum_social_grid/src/courtesy.hpp).

Gặp người trong hành lang thì cả hai bản dùng chung một cách né, xem [JMID.md](JMID.md#gặp-người-trong-hành-lang).

## Thoát mắc kẹt mà không lao vào vật cản

Sau 6 s không tiến được 10 cm, robot so các lối: đi tiếp vòng trái hoặc phải, dạt ngang, lùi. Quy tắc:

- Mọi điểm trên lối phải trống trên costmap, tính cả khung robot cộng 4 cm. Ô chưa biết coi như có vật cản.
- Chỉ lùi trên đúng vệt robot vừa đi qua, tối đa 40 cm, 0,10 m/s. Phía sau không có cảm biến nhìn sàn.
- Không được nguy hiểm cho người hơn là đứng yên.
- Kiểm tra lại 20 lần mỗi giây. Có nghi ngờ là đứng lại.
- Tối đa 4 lần tại một chỗ, rồi đứng yên và nhường cho phần hồi phục của Nav2.
- Người phía trước sắp đi khỏi thì chờ, tối đa 5 s.

Lối thoát chỉ là đề xuất cho MPPI. Các critic vật cản, `collision_monitor` và STOP vẫn có quyền cuối cùng.

## Đám đông 12 người

Robot đếm số người dự kiến gặp, trung bình trên 20 kịch bản. Từ 2 người trở lên, và không khe nào an toàn, nó tìm chỗ đứng gần đó
ít cản đường nhất. Nó chỉ nép khi chỗ đó thật sự ngoài luồng người **và** tới kịp trước khi họ đến. Nếu không, nó né như bình thường.

12 người, ba cảnh, 6 lần gieo mỗi cảnh, trung bình. Không lần nào chạm người.

| | Đoàn cắt ngang | Đoàn chừa lối 1,1 m | Hành lang chật, chừa 0,6 m |
|---|---|---|---|
| Không nép | cách người 59 cm, 20,4 s | 41 cm, 23,3 s | 21 cm, 27,6 s |
| Nép ở mọi chỗ ít cản nhất | 95 cm, 19,4 s | 24 cm, 28,4 s | 16 cm, 30,1 s |
| **Chỉ nép khi ra hẳn ngoài luồng (đang dùng)** | **95 cm, 19,4 s** | 38 cm, 25,7 s | 19 cm, 28,8 s |

- **Được:** đoàn cắt ngang thì robot dừng trước luồng người, chờ qua hết rồi đi, không chen vào giữa.
- **Chưa được:** đoàn đi ngược chiều trong hành lang hẹp. Robot dạt ngang chỉ khoảng 0,19 m/s, thường không kịp ra mép trước khi họ tới.
  Đứng kẹt giữa hai làn còn làm phiền người hơn đi tiếp, nên bản đang dùng không nép trong trường hợp đó.

## Người bị che khuất

`social_memory:=2.5`, bật sẵn. Người đang đi mà mất dấu vẫn nằm trong 20 kịch bản ở nơi dự báo cuối cùng nói, tối đa 2,5 s, trừ khi LiDAR thấy chỗ đó
trống. Cách làm và số đo cho cả JMID, Near-Far và robot không có AI: [BAO_CAO_MAT_DAU.md](BAO_CAO_MAT_DAU.md).

## Kết quả

### Độ bất định, ngày validation 17/05, 9.221 cửa sổ, chấm một lần

Vùng đáng lẽ chứa 80 % vị trí thật, thực tế chứa:

| | 0,4 s | 1,2 s | 2,4 s | 3,6 s | 4,8 s | Lệch trung bình mọi mức |
|---|---|---|---|---|---|---|
| Trước | 53 % | 60 % | 54 % | 48 % | 43 % | 17,5 điểm |
| Sau | 77 % | 80 % | 75 % | 72 % | 69 % | 4,7 điểm |

Hai số chọn trên 6 phiên của ngày train mà mạng chưa thấy. Sai số vị trí không đổi vì mạng không đổi.
Kéo giãn chính các kịch bản theo hướng, thời gian hay tốc độ cũng đã thử, không có ích.

### Né người, vòng kín với quỹ đạo người thật

Người trong dữ liệu không né robot, sàn trống, chưa có costmap. Đây không phải tỉ lệ va chạm của robot thật, chỉ để so các bản.
Ngưỡng chọn trên 242 tình huống ngày train. Validation 153 tình huống, chạy một lần. Tập test chưa mở.
Trong ngoặc là khoảng tin cậy 95 % của mức chênh so với `near_far`, tính theo phiên.

| Validation | Va chạm | Không kịp phản ứng | Nhường nhầm khi đường trống | Thời gian mất thêm |
|---|---|---|---|---|
| `near_far`, chỉnh ngưỡng như `jmid` | 22,9 % | 4,4 % | 22,2 % | 12,2 % |
| `jmid` | 24,2 % (−4 đến +7) | 4,4 % | 35,2 % (+3 đến +24) | 13,4 % (0 đến +2) |
| `jmid_risk` | 25,5 % (−4 đến +9) | 5,5 % | 50,0 % (+14 đến +37) | 17,6 % (+4 đến +7) |

- Vòng dò đầu, trên nửa số cảnh train, cho thấy bản xét rủi ro ít lọt dưới 10 cm hơn. Trên đủ 242 cảnh thì lợi thế đó biến mất.
- Khi xem từng va chạm của `jmid`, khoảng 90 % là người sẽ đâm vào cả khi robot đứng yên. Đổi cách chấm rủi ro khó giảm thêm phần này.

### Mắc kẹt và đám đông, cảnh có tường, người biết phản ứng

12 cảnh: người đứng chắn, đối đầu, nhóm nói chuyện, cửa, thùng chưa có trên bản đồ, lối bị bịt, người đứng sau lưng, ba cảnh 12 người, cắt ngang.
4 lần gieo mới mỗi cảnh, 48 lượt mỗi bản. Có LiDAR, costmap, `collision_monitor` và phần hồi phục của Nav2.
Đo khi chưa có phần nhớ người bị che, với bản mô phỏng cũ quên người sau 0,8 s. Số đo mới: [BAO_CAO_MAT_DAU.md](BAO_CAO_MAT_DAU.md).

| | Tới đích trong 45 s | Thời gian | Chạm tường | Chạm người khi robot đang chạy |
|---|---|---|---|---|
| `near_far`, chỉnh ngưỡng như `jmid` | 98 % | 21,8 s | 0 | 1 |
| `jmid` | 96 % | 22,7 s | 0 | 0 |
| `jmid_risk`, tắt thoát kẹt và nép | 98 % | 21,4 s | 0 | 0 |
| `jmid_risk` | 98 % | 21,8 s | 0 | 0 |

- Bốn bản gần ngang nhau. Chênh lệch này chưa đủ để nói bản nào hơn.
- Thoát mắc kẹt an toàn, nhưng chưa cho lợi ích đo được: MPPI xét rủi ro cùng phần hồi phục có sẵn đã tự gỡ gần hết.
- Can thiệp sớm sau 2,5 s làm cảnh nhóm người tệ hơn (5 đến 6 trên 8 lần tới đích, so với 7), sau 6 s thì không (8 trên 8). Vì vậy đang dùng 6 s, trước mốc 8 s của Nav2.

## Thời gian thực trên Orin Nano

Một chu kỳ MPPI phải xong trong 50 ms. Đo trong mô phỏng, cả chu kỳ chứ không riêng phần xét người:

| | Trung vị | p95 | Lâu nhất |
|---|---|---|---|
| 12 người cùng lúc | 5,1 ms | 16,1 ms | 27,3 ms |
| 5 người cắt ngang, máy rảnh | 5,1 ms | 9,3 ms | 10,8 ms |
| Như trên, 8 tiến trình nặng, không chia nhân | 9,1 ms | 16,2 ms | 22,9 ms |
| Như trên, 8 tiến trình nặng, chia nhân | 5,2 ms | 9,4 ms | 10,9 ms |

- **Chia nhân, tự động:** nhân 4 và 5 dành cho điều khiển (MPPI, bộ làm mượt, `collision_monitor`, cầu lệnh, micro-ROS, EKF, LiDAR).
  YOLO, camera, dự báo, planner và RViz ở nhân 0 đến 3. Không cần quyền root. Tắt: `export DYNAMUHSIM_PIN_CORES=0`.
- **Khoá xung, tự bật khi cần:** `bash jetson_realtime.sh status | on | off`. `on` lưu trạng thái cũ rồi khoá ở mức cao nhất,
  `off` trả lại. Cần sudo, mất khi khởi động lại. Web và terminal in một dòng cho biết xung đã khoá chưa.
- Không tự khoá xung vì máy từng tự khởi động lại khi ở MAXN_SUPER, [chưa rõ nguyên nhân](diagnostics/2026-12-20-jetson-reset.md).
- Kế hoạch tính một lần mỗi chu kỳ thay vì ba. Người mà mọi kịch bản đều ở xa được bỏ qua.

## Chạy

```bash
cd ~/DynamuhSim-Hardware-jmid-risk
DYNAMUHSIM_WS=~/dynamuhsim_jmid_risk_ws bash setup_social.sh      # chỉ lần đầu
bash jetson_realtime.sh on                                       # tuỳ chọn
bash start_social_demo.sh --synthetic social_profile:=jmid_risk   # người giả, motor tắt
bash v4.sh web TEN_BAN_DO social_profile:=jmid_risk               # Nav2 và AI, chờ lệnh từ web
bash v4.sh bridge readonly                                       # cầu nối của ~/DynamuhSim-Website-jmid-risk
```

Web hiện robot đang nhường, nép chờ, hay đang thoát mắc kẹt bằng lối nào, từ `/social/decision`.
Tắt riêng từng phần trong `JMID_RISK` ở [social.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/social.py):
`stuck_after: 0.0` tắt thoát mắc kẹt, `crowd: 0.0` tắt nép chờ.

## Chưa làm được

- Nép vào mép hành lang khi đoàn người đi ngược chiều đã ở gần, xem trên. Hướng thử tiếp: quay đầu chạy ra mép với 0,48 m/s thay vì dạt ngang,
  hoặc học tương tác xã hội bằng world model hay RL.
- Hai người đứng nói chuyện cách nhau 1 m: đường đi toàn cục vẫn vẽ xuyên giữa họ, robot có lúc lách qua giữa thay vì vòng ngoài.
- Chưa chạy với người thật, trượt bánh, lỗi nhận dạng hay lỗi định vị.

Làm lại phép đo: [calibrate_jmid.py](../ros2/mecanum_social_grid/tools/calibrate_jmid.py),
[explore.py](../ros2/mecanum_social_grid/tools/ablation/explore.py), [world.py](../ros2/mecanum_social_grid/tools/ablation/world.py).
