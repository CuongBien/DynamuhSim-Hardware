# Báo cáo: người bị che khuất · Không AI, Near-Far và JMID

**Chỉ chạy trong mô phỏng và trên dữ liệu ghi sẵn (THÖR-MAGNI, các ngày train). Chưa lái robot thật với người thật.
Tỉ lệ chạm ở đây không phải tỉ lệ va chạm của robot, chỉ để so các bản với nhau.**

**Kết luận**

- **Có, giới hạn 0,5 s làm cả hai mô hình yếu đi, và yếu như nhau.** Che một người 2,5 s thì robot chỉ còn biết họ 25 % thời gian. Sau khi sửa là 51 % với JMID và 49 % với Near-Far.
- **JMID xét rủi ro được lợi rõ.** Người khuất sau vách rồi bước ra cắt đường robot: chạm 38 trên 40 lượt trước khi sửa, 13 trên 40 sau khi sửa.
- **JMID thường được lợi ít hơn** (36 còn 23). **Near-Far gần như không** (38 và 37), ngang robot không có AI (37).
- **Cái giá:** người dừng lại hoặc quay về sau vách thì `jmid_risk` mất thêm 1,3 đến 1,4 s mỗi chuyến vì vẫn chờ họ.
- **Trên quỹ đạo người thật ghi sẵn thì chưa thấy lợi.** Tỉ lệ va chạm gần như không đổi ở cả ba bản, và phần lớn va chạm ở đó không phải do che khuất.

## Chỗ sai

Một người mất dấu quá 0,5 s là biến khỏi dự báo (`MAX_GAP_NS` trong [tracking.py](../ros2/mecanum_social_grid/scripts/tracking.py)),
dù dự báo gần nhất của họ còn nói tới 4,8 s. Robot khi đó lái như thể lối đi trống.

- Near-Far và JMID luôn mất đúng cùng những người, vì phần này nằm trước mạng.
- Bộ hợp nhất C++ cũng xoá người sau 1,2 s, người đứng yên sau 0,65 s. Chỉ sửa số 0,5 thì tối đa được 1,2 s.
- Khi hiện lại, họ không phải chờ đủ lịch sử 0,7 s: `social_warm_start` cho dự báo theo vận tốc sau khoảng 0,3 s.
- Không nhánh nào trong kho mã đang đặt 2,5 s cho chỗ này. Tất cả đều là 0,5 s và 1,2 s.

**Hay gặp không?** 13,9 phút ghi, robot đứng yên: 467 lần có người bị che, 34 % lâu hơn 0,5 s, 10 % lâu hơn 1,2 s, 1 % lâu hơn 2,8 s.

## Đã sửa gì

`social_memory:=2.5`, bật sẵn với `near_far`, `jmid`, `jmid_risk`. Mã: [memory.py](../ros2/mecanum_social_grid/scripts/memory.py).

- Người **đang đi** mà mất dấu vẫn được chờ ở nơi dự báo cuối cùng nói, tối đa 2,5 s.
- Người đứng yên thì không cần nhớ: LiDAR và costmap vẫn thấy họ. Bản đầu có nhớ cả họ, và robot kẹt trước hai người đứng nói chuyện.
- LiDAR nhìn xuyên qua chỗ đó hai lần liên tiếp thì xoá ngay.
- Hiện lại dưới ID mới ở gần đó thì nhận lại ID và lịch sử cũ.
- Vị trí đoán không bao giờ được đưa vào mạng như số đo.
- RViz ghi `out of sight - expected here` cạnh họ.

Tắt: `social_memory:=0`. Các profile khác, kể cả `dual` mặc định, không đổi.

## Dự báo có còn biết người bị che không

158 cảnh, mỗi cảnh che 2,5 s một người sắp đi gần robot. Số của JMID, Near-Far chênh tối đa 2 điểm.

| | Còn biết người đó | Sai vị trí | Còn biết ngay lúc họ hiện lại | Người ma mỗi khung hình, lúc bình thường |
|---|---|---|---|---|
| Không che ai | 80 % | 6 cm | 84 % | |
| Trước (0,5 s) | 25 % | 19 cm | 9 % | 0,13 |
| Chỉ nâng lên 1,2 s | 50 % | 30 cm | 15 % | 0,22 |
| Chỉ nâng lên 2,5 s | 67 % | 40 cm | 38 % | 0,32 |
| Chỉ nâng lên 4 s | 68 % | 40 cm | 46 % | 0,41 |
| **Bản sửa, nhớ 2,5 s** | **51 %** | **34 cm** | **25 %** | **0,15** |

"Người ma" là người được dự báo ở nơi không có ai trong vòng 1,2 m. Vì vậy không chọn cách chỉ nâng số:
người ma tăng 2,5 lần, và Near-Far còn va chạm nhiều hơn (19,0 % lên 24,1 %, khoảng tin cậy 95 % của mức tăng: 1 đến 9 điểm).
4 s gần như không hơn 2,5 s. Che 1 s thì bản sửa còn biết 74 %, trước đây 47 %.

## Lái trong cảnh có tường

Có LiDAR, costmap, `collision_monitor`, phần hồi phục của Nav2. Robot không AI cũng có đủ các phần đó, chỉ thiếu dự báo người.
Người trong cảnh **cố ý không nhìn robot và không né**, nên đây là trường hợp khó.

### Người khuất sau vách rồi bước ra cắt đường, 40 lượt mỗi bản

Khuất 1 đến 2,5 s, hiện ra 1 đến 1,5 s trước lúc gặp robot.

| | Chạm người, trước | Chạm người, sau khi sửa | Thời gian tới đích, trước → sau |
|---|---|---|---|
| Không AI | 37 / 40 | không áp dụng | 21,8 s |
| Near-Far | 38 / 40 | 37 / 40 | 21,0 → 20,1 s |
| JMID | 36 / 40 | 23 / 40 | 22,3 → 21,0 s |
| **JMID xét rủi ro** | 38 / 40 | **13 / 40** | 22,0 → 19,8 s |

- Ở cảnh này không lượt nào sửa xong lại thành chạm người. JMID cứu 13 lượt, `jmid_risk` cứu 25 lượt.
- 16 lượt chạy trước, 24 lượt gieo mới để xác nhận. Hai phần cho cùng kết luận.
- **Vì sao Near-Far không được lợi:** nó có biết người sau vách, nhưng 65 % thời gian vẫn chọn đi tiếp vì xác suất chưa tới ngưỡng,
  và chỉ né khoảng 0,9 s trước lúc gặp. `jmid_risk` né từ khoảng 2,4 s trước, khi chưa sửa là 0,85 s.
- Robot vẫn chạm 13 trên 40 lượt. Đi chậm lại khi tới gần góc khuất, kể cả khi chưa thấy ai, là hướng cần làm tiếp.

### Người dừng lại hoặc quay về sau vách, năm người giữa ba cột

| | Dừng sau vách, 16 lượt | Quay về, 8 lượt | Năm người giữa ba cột, 8 lượt |
|---|---|---|---|
| Không AI | 16,6 s | 16,8 s | chạm 5, 18,4 s |
| Near-Far, trước → sau | 16,5 → 16,6 s | 16,7 → 16,7 s | chạm 1 → 0, 16,4 → 16,3 s |
| JMID, trước → sau | 16,6 → 17,1 s | 16,7 → 17,5 s | chạm 1 → 0, 16,2 → 16,1 s |
| JMID xét rủi ro, trước → sau | 16,5 → 17,8 s | 16,7 → 18,1 s | chạm 1 → 1, 16,6 → 16,6 s |

Hai cột đầu không bản nào chạm người. Cột cuối cho thấy lợi ích của AI nói chung, 8 lượt là ít nên chưa nói được bản nào hơn.

### Chạy lại 12 cảnh cũ

Người đứng chắn, đối đầu, nhóm nói chuyện, cửa, thùng lạ, lối bị bịt, ba cảnh 12 người... 48 lượt mỗi bản. Mục đích là chắc rằng phần nhớ không làm gì tệ đi.

| | Tới đích trong 45 s | Thời gian, trước → sau | Chạm người, trước → sau |
|---|---|---|---|
| Không AI | 48 / 48 | 18,3 s | 6 |
| Near-Far | 48 → 48 | 20,1 → 20,1 s | 3 → 3 |
| JMID | 47 → 47 | 21,4 → 21,7 s | 2 → 3 |
| JMID xét rủi ro | 47 → 48 | 21,6 → 21,0 s | 0 → 1 |

- Không bản nào chạm tường.
- Lượt chạm thêm của `jmid_risk` là robot lách qua giữa hai người đứng nói chuyện cách nhau 1 m, điểm yếu đã biết. Trước khi sửa, đúng lượt đó robot không tới được đích.
- Robot không AI nhanh nhất nhưng chạm người nhiều nhất.
- Với 12 người, một chu kỳ MPPI của `jmid_risk` mất 6,4 ms ở trung vị, 17,3 ms ở p95, lâu nhất 47 ms khi máy đang chạy nhiều mô phỏng cùng lúc. Giới hạn là 50 ms.

## Lái với quỹ đạo người thật ghi sẵn

Sàn trống, người không né robot. Không so được với robot không AI ở đây: không có costmap thì nó không thấy gì cả.
Trong ngoặc là khoảng tin cậy 95 % của mức chênh so với trước khi sửa, tính theo phiên.

| Va chạm | Che 2,5 s, 158 cảnh: trước | sau | Không che ai, 242 cảnh: trước | sau |
|---|---|---|---|---|
| Near-Far | 19,0 % | 18,4 % (−4 đến +2) | 21,5 % | 21,1 % (−2 đến +2) |
| JMID | 22,8 % | 20,9 % (−5 đến 0) | 23,1 % | 22,3 % (−2 đến 0) |
| JMID xét rủi ro | 24,1 % | 22,2 % (−5 đến +1) | 20,2 % | 21,5 % (0 đến +3) |

| Nhường nhầm khi đường trống | Che 2,5 s: trước | sau | Không che ai: trước | sau |
|---|---|---|---|---|
| Near-Far | 46,9 % | 48,4 % (0 đến +6) | 50,5 % | 50,5 % (−3 đến +3) |
| JMID | 43,8 % | 51,6 % (+2 đến +15) | 43,0 % | 45,2 % (0 đến +5) |
| JMID xét rủi ro | 60,9 % | 64,1 % (0 đến +9) | 67,7 % | 66,7 % (−5 đến +2) |

- Người bị che ở đây hiện lại 1 s trước lúc gặp robot. Ngay cả khi không che ai, tỉ lệ va chạm cũng gần như vậy: 19,0 %, 20,9 % và 17,1 %.
- **`jmid_risk` có thể tệ đi chút ít khi không che ai:** va chạm ở 52 thay vì 49 trên 242 cảnh.
- Khi che 2,5 s, `jmid_risk` mất thêm 1,9 % thời gian (11,6 % lên 13,5 %), JMID nhường nhầm nhiều hơn 8 điểm.
- Che 1 s cũng không bản nào đổi đáng kể: Near-Far 20,3 → 20,9 %, JMID 22,2 → 21,5 %, `jmid_risk` 20,9 → 20,3 %.

## Nên dùng bản nào

| | Hợp với |
|---|---|
| `jmid_risk` | Nơi có góc khuất, cột, cửa, đoàn người cắt ngang. Chậm và hay nhường hơn |
| `near_far` | Nơi trống, cần đi nhanh và ít nhường nhầm |
| Không AI | Chỉ để đối chứng |

Mặc định của từng nhánh: [CHAY_DEMO.md](CHAY_DEMO.md).

## Giới hạn

- Mô phỏng: người thật thường nhìn thấy robot và né, chưa có trượt bánh, lỗi nhận dạng hay lỗi định vị.
- Số người ma và số cảnh che lấy từ ngày train. Ngày validation không dùng lại, tập test chưa mở.
- Các nhánh `feat/near-far-forecast`, `feat/jmid-joint-forecast` và V4 chưa có phần sửa này.

Làm lại: [world.py](../ros2/mecanum_social_grid/tools/ablation/world.py) với `--only hidden_cross,hidden_stop,hidden_turn,pillars`,
cấu hình `"profile": "none"` là không AI, `"memory": 2.5` là bản sửa. Kiểm tra: [check_memory.py](../ros2/mecanum_social_grid/test/check_memory.py).
