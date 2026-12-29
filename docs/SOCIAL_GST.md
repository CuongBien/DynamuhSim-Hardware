# GST · Dự báo cả người robot mới thấy trong chốc lát

Nhánh `feat/social-gst` ghép Full52 với Gumbel Social Transformer ([Huang và cộng sự, IEEE RA-L 2022](https://arxiv.org/abs/2107.07056)):
`social_mode:=mppi social_profile:=gst social_planning:=predictive`.
`social_profile:=dual` chạy lại [V4](SOCIAL_V4.md), `social_profile:=near_far` chạy [gần và xa](GAN_XA.md).
**Chưa build engine trên Jetson, chưa chạy với camera thật, chưa lái robot thật.**

## Kết luận

GST **dự báo tốt nhất** trong các model đã thử, tính trung bình mọi người trên dữ liệu công khai trọn vẹn. Robot ảo dùng nó **an toàn ngang V4, chưa hơn**.

| Câu hỏi | Trả lời |
|---|---|
| Dự báo có tốt hơn V4 không? | Có. Ngày test của THÖR-MAGNI: 2,30 so với 2,42 m sau 4,8 s, người rẽ 4,56 so với 5,23 m |
| Có tốt trên benchmark chuẩn không? | Có, tính chung mọi người: ETH/UCY 0,50/1,07 m, vận tốc không đổi 0,52/1,14 m. Riêng người rẽ thì chưa tốt nhất |
| Dự báo người mới xuất hiện sớm hơn? | Có. Mạng bắt đầu sau 0,4 s thay vì 0,7 s |
| Robot có va chạm ít hơn không? | **Không.** 34,6 % so với 34,6 % ở 153 cảnh, 43,1 % so với 42,5 % khi người bước ra ở 2,5 m, đều trong sai số |
| Đổi lại mất gì? | Robot ảo đi chậm hơn 6 % và dừng 0,39 thay vì 0,20 lần mỗi cảnh, vì bộ né được đặt thận trọng hơn |

## Cách hoạt động trên robot

Phần cứng giữ nguyên: Jetson Orin Nano, D435i 640×480 ở 15 Hz, RPLIDAR C1, YOLO26n. MPPI và mọi tham số Nav2 không đổi.
Bộ né V4 có thêm hai ngưỡng chỉnh được, giữ giá trị cũ cho mọi profile khác.

1. Full52 dự báo 1,2 s đầu, bước 0,1 s, như V4.
2. [GST](../ros2/mecanum_social_grid/scripts/gst_core.py) dự báo tiếp tới 4,8 s, phủ hết 1,75 s của MPPI và 3,5 s của bộ né. Nó đọc 8 vị trí cách nhau 0,4 s
   **kèm mặt nạ**: bước nào camera và LiDAR không thấy người thì để trống, không nội suy qua khoảng trống trên 0,3 s.
3. Người vừa xuất hiện được mạng dự báo từ **0,4 s**, thay vì 0,7 s. Trước đó node dùng vận tốc của bộ hợp nhất như cũ.
4. Khi người bị che, dự báo tiếp tục từ lần đo thật cuối cùng, tối đa 0,5 s.
5. Người mới thấy tối đa 4 bước có vùng bất định riêng, phương sai gấp 1,9 đến 2,2 lần người đã thấy lâu. Bộ né V4 vì vậy biết mình chưa chắc về họ.

## Vì sao không dùng thẳng pretrained của CrowdNav

Đã nạp đúng checkpoint `sj_rand` (khớp mã tác giả tới 1e-6) và đo:

| Quan sát | Số đo |
|---|---|
| Học từ 20 người mô phỏng bằng ORCA, không phải người thật | Dataset ghi trong checkpoint là `sj_rand` |
| Với 8 đến 20 người đi thẳng thì tốt, với 1 người thì hỏng | Sai số sau 1,25 s: 0,07 m so với 0,21 m, xấu nhất 0,76 m |
| Phần Gumbel chọn cạnh bị tắt (`spatial_num_heads_edges=0`), vị trí người khác không đi vào mạng | Người cách 2 m và 200 m cho cùng một dự báo |
| Tầm 1,25 s, ngắn hơn 1,75 s của MPPI | |
| Trên người thật kém vận tốc đều | Sai số sau 1,2 s, trung bình 5 cảnh ETH/UCY: 0,36 m so với 0,17 m |

Hành lang trường thường có 1 đến 4 người, đúng vùng pretrained hỏng. Vì vậy mạng được huấn luyện lại trên người thật.

## Dữ liệu

Chỉ dùng bộ công khai, trọn vẹn, qua một định dạng chung ([standard.py](../ros2/mecanum_social_grid/tools/benchmark/standard.py)). Mọi dòng của mọi file đều được dùng.

| Bộ | Phần dùng | Bản ghi | Người | Quỹ đạo đủ khung | Quỹ đạo thiếu khung |
|---|---|---:|---:|---:|---:|
| ETH/UCY | 5 cảnh, leave-one-out | 6 | 1.950 | 33.654 | 7.999 |
| SDD | train / validation / test | 31 nơi | 6.658 / 1.111 / 1.732 | 6.402 / 647 / 1.472 | 37.161 / 3.921 / 8.600 |
| THÖR-MAGNI v2.0 | train / validation / test theo ngày | 32 / 10 / 10 phiên | 214 / 70 / 70 | 101.827 / 37.004 / 34.900 | 5.185 / 873 / 1.323 |

"Thiếu khung" là người vào cảnh muộn hoặc bị mất dấu **ngay trong dữ liệu gốc**, không phải do chương trình che đi.

Kiểm tra đồng bộ, chạy tự động mỗi lần dựng dữ liệu:

- Số quỹ đạo test đầy đủ của ETH/UCY đúng bằng các bài báo: 181, 1.053, 24.334, 2.253 và 5.833.
- Không file nào và không người đang đi nào nằm ở hai phần train, validation, test của cùng một bài toán.
- **Cảnh `eth` có đồng hồ sai:** video bị tua nhanh, bước 0,4 s thật ra là 0,67 s ([SR-LSTM, CVPR 2019](https://arxiv.org/abs/1903.02793)). Tốc độ đi trung vị 2,49 m/s,
  sửa xong là 1,50 m/s. Benchmark giữ 0,4 s như các bài báo, mạng cho robot học bản đã sửa.
- SDD có xe đạp và ô tô. Mạng cho robot bỏ các đối tượng nhanh hơn 3 m/s.

## Kết quả trên benchmark chuẩn

Mọi model chấm trên cùng cửa sổ, 3,2 s quan sát, 4,8 s dự báo, **một dự báo duy nhất** cho mỗi người. Bài báo thường lấy tốt nhất trong 20 mẫu, robot không
làm vậy được vì không biết trước mẫu nào đúng. Đơn vị mét, ADE/FDE.

### ETH/UCY leave-one-out và SDD

| Người thấy đủ khung | eth | hotel | univ | zara1 | zara2 | Trung bình | SDD |
|---|---|---|---|---|---|---|---|
| Vận tốc không đổi | 1,00/2,23 | 0,32/0,62 | **0,52**/1,17 | 0,43/0,96 | 0,33/0,73 | 0,52/1,14 | 0,68/1,35 |
| Social-STGCNN | 1,30/2,40 | 0,71/1,39 | 0,69/1,36 | 0,50/1,03 | 0,44/0,90 | 0,73/1,42 | - |
| Social-Implicit | 0,95/2,12 | 0,32/0,60 | 0,56/1,20 | 0,45/0,97 | 0,34/0,74 | 0,53/1,13 | 0,67/1,31 |
| **GST**, trung bình các seed | **0,91/2,03** | **0,26/0,49** | 0,54/**1,15** | 0,44/**0,94** | 0,33/**0,72** | **0,50/1,07** | **0,63/1,25** |

| Người thấy thiếu khung | eth | hotel | univ | zara1 | zara2 | Trung bình | SDD |
|---|---|---|---|---|---|---|---|
| Vận tốc không đổi | 1,17/2,42 | 0,50/0,99 | 0,66/1,46 | 0,52/1,10 | 0,58/1,31 | 0,69/1,46 | 0,75/1,50 |
| Social-STGCNN | 1,99/3,79 | 1,52/3,16 | 0,82/1,63 | 0,55/1,10 | 0,64/1,29 | 1,10/2,19 | - |
| Social-Implicit | 1,17/2,38 | 0,60/1,19 | 0,68/1,47 | 0,52/1,07 | 0,58/1,26 | 0,71/1,47 | 0,74/1,46 |
| **GST** | **1,06/2,13** | **0,46/0,93** | 0,66/**1,44** | **0,50/1,03** | **0,55/1,18** | **0,65/1,34** | **0,70/1,40** |

- GST huấn luyện 3 seed trên ETH/UCY và 2 seed trên SDD. Trung bình 5 cảnh giữa các seed lệch tối đa 0,01 m.
- Social-STGCNN và Social-Implicit dùng checkpoint công bố của tác giả, cũng leave-one-out. Bản port Social-Implicit tái lập đúng bảng của bài báo.
- Lợi thế so với vận tốc không đổi là 6 % FDE khi thấy đủ khung và 8 % khi thiếu khung. Mức này là thật nhưng không lớn.
- **Người rẽ ≥ 45° thì GST không tốt nhất trên hai bộ này.** FDE trung bình 5 cảnh ETH/UCY: Social-STGCNN 2,88, GST 3,31, Social-Implicit 3,43, vận tốc
  không đổi 3,71 m. SDD: Social-Implicit 4,28, GST 4,67, vận tốc không đổi 5,42 m. Nhóm này ít người: eth 6, hotel 5, SDD 62 quỹ đạo. Ở univ, nơi có 1.867
  quỹ đạo rẽ, Social-STGCNN 2,61 và GST 2,62 m.
- Bản có đồ thị thưa (mỗi người chú ý tối đa một người khác, phần Gumbel của bài báo) kém hơn: 0,51/1,11 m khi đủ khung và 0,67/1,40 m khi thiếu khung.
  Robot dùng bản mọi người chú ý lẫn nhau.

### Tái lập Bảng I của bài báo GST

Cách chia của tác giả: 80 % đầu mỗi cảnh để học, 20 % cuối để chấm. AOE/FOE, mét:

| | eth | hotel | univ | zara1 | zara2 | Trung bình |
|---|---|---|---|---|---|---|
| GST trong bài báo | 0,96/2,09 | 0,21/0,38 | 0,50/1,08 | 0,40/0,86 | 0,32/0,70 | 0,48/1,02 |
| GST ở đây, 2 seed | 0,87/1,89 | 0,19/0,32 | 0,54/1,15 | 0,41/0,88 | 0,31/0,67 | 0,46/0,98 |
| Vận tốc không đổi | 0,97/2,11 | 0,34/0,63 | 0,52/1,16 | 0,41/0,90 | 0,31/0,69 | 0,51/1,10 |

Bài báo không so với vận tốc không đổi. Theo cách chia này GST chỉ hơn rõ ở hotel.

### THÖR-MAGNI: mạng đang chạy trên robot

Mọi cửa sổ của mọi phiên, vị trí thật, không cảm biến mô phỏng, qua đúng mã của robot. Ngày test chỉ mở **một lần**, sau khi đã chốt mạng và mọi tham số.
Sai số sau 4,8 s, mét. Ngoặc vuông là khoảng tin cậy 95 % của mức hơn GST, lấy lại mẫu theo phiên.

| **Ngày test**, 36.223 lượt | Thấy đủ khung | Người rẽ ≥ 45° | Thiếu khung | Chỉ thấy 2 đến 3 bước | Elip 80 % chứa vị trí thật |
|---|---|---|---|---|---|
| Vận tốc không đổi | 2,65 [+0,31; +0,40] | 6,03 | 2,86 | 3,21 | - |
| Social-STGCNN | 2,55 [+0,22; +0,28] | 5,11 | 2,94 | 3,15 | - |
| Social-Implicit | 2,60 [+0,26; +0,33] | 5,61 | 2,90 | 3,17 | - |
| V4 (`dual`) | 2,42 [+0,10; +0,15] | 5,23 [+0,61; +0,72] | 2,67 [-0,03; +0,07] | 2,98 [+0,03; +0,17] | 53 % |
| `near_far` | 2,37 [+0,05; +0,10] | 5,08 [+0,38; +0,70] | 2,85 [+0,10; +0,35] | 3,08 [+0,07; +0,41] | 83 % |
| **GST** | **2,30** | **4,56** | **2,65** | **2,88** | **84 %** |

| **Ngày validation**, 37.877 lượt | Thấy đủ khung | Người rẽ ≥ 45° | Thiếu khung | Chỉ thấy 2 đến 3 bước | Elip 80 % chứa vị trí thật |
|---|---|---|---|---|---|
| Vận tốc không đổi | 3,08 [+0,33; +0,39] | 5,73 | 3,20 | 3,79 | - |
| V4 (`dual`) | 2,86 [+0,12; +0,16] | 5,19 [+0,57; +0,63] | **3,09** [-0,10; -0,04] | **3,66** [-0,21; -0,03] | 45 % |
| `near_far` | 2,73 [-0,02; +0,04] | 4,83 [+0,17; +0,32] | 3,26 [+0,05; +0,14] | 3,82 [-0,03; +0,11] | 77 % |
| **GST** | **2,72** | **4,58** | 3,16 | 3,77 | **79 %** |

- Người rẽ là chỗ GST hơn rõ nhất trên THÖR-MAGNI, ở cả hai ngày. Tới 1,2 s GST, V4 và `near_far` giống nhau vì đều dùng Full52.
- Người đi thẳng: ba bộ dự báo ngang nhau ở ngày test (1,88 đến 1,90 m). Ở ngày validation `near_far` tốt hơn GST 5 cm [3; 8].
- Với người thiếu khung, so với V4: tốt hơn hoặc ngang ở ngày test, kém hơn ở ngày validation. **Chưa kết luận được** GST hơn V4 ở nhóm này trên THÖR-MAGNI.
- GST biết mình không chắc đúng mức nhất. V4 quá tự tin: elip 80 % chỉ chứa khoảng một nửa.

Mạng trên robot học từ mọi cảnh ETH/UCY, phần train và validation của SDD và 26 phiên train của THÖR-MAGNI. 6 phiên train còn lại chọn seed, thời điểm dừng
và hệ số hiệu chỉnh. Nó không học từ ngày validation hay test. Ba seed cho sai số 2,66 đến 2,67 m (mới thấy) và 2,49 đến 2,52 m (thấy lâu) trên 6 phiên đó.

## Kiểm thử kỹ thuật cho robot

Phần này dùng **quỹ đạo người thật với cảm biến mô phỏng**, để kiểm mã chạy đúng trên robot và so các cấu hình. Không phải bằng chứng về độ an toàn.

Vòng kín dùng MPPI và critic thật, bộ hợp nhất C++ thật, cảm biến mô phỏng theo D435i (15 Hz, góc nhìn 66°, trễ 80 đến 110 ms) và RPLIDAR C1 (10 Hz).
Mỗi hàng là 153 cảnh từ 10 phiên của ngày validation. Ngoặc vuông: chênh lệch với V4+ theo từng cảnh, khoảng tin cậy 95 %.

| | Va chạm (%) | Không kịp phản ứng (%) | Nhường nhầm (%) | Quãng đường 6 s (m) | Số lần dừng | Độ giật (m/s³) |
|---|---|---|---|---|---|---|
| M0, vận tốc đều, bộ né V3 | 32,7 | 19,8 | 81,8 | 2,20 | 0,41 | 29,8 |
| E3, Full52, bộ né V3 | 30,7 | 18,7 | 83,6 | 2,18 | 0,35 | 30,7 |
| V4+ | 34,6 | 17,6 | 89,1 | 2,35 | 0,20 | 30,4 |
| `near_far` | 35,3 [-4,6; +5,3] | 19,8 [-2,5; +5,8] | 61,8 [-35,7; -15,9] | 2,42 [+0,04; +0,09] | 0,05 [-0,22; -0,08] | 29,6 [-1,5; -0,1] |
| **GST** | 34,6 [-4,6; +4,6] | 15,4 [-5,4; 0,0] | 90,9 [0,0; +5,4] | 2,22 [-0,16; -0,10] | 0,39 [+0,05; +0,35] | 31,3 [+0,4; +1,5] |

Va chạm: không cấu hình nào khác V4+ quá sai số. `near_far` đi êm và nhanh nhất, ít nhường nhầm nhất. GST kịp phản ứng nhiều nhất nhưng dừng nhiều hơn.

**Người như vừa bước ra khỏi cửa:** cùng quỹ đạo thật, nhưng robot chỉ thấy người khi họ vào trong 2,5 m.

| | Va chạm (%) | Không kịp phản ứng (%) | Nhường nhầm (%) | Chờ mạng dự báo (s) | Đi khỏi trước khi mạng kịp dự báo (%) |
|---|---|---|---|---|---|
| V4+ | 42,5 | 50,5 | 10,9 | 0,71 | 11,6 |
| `near_far` | 41,8 [-2,0; 0,0] | 48,4 [-4,6; 0,0] | 10,9 [0,0; 0,0] | 0,71 | 11,6 |
| **GST** | 43,1 [-1,3; +2,6] | 47,3 [-6,1; 0,0] | 14,5 [0,0; +9,8] | **0,39** | **8,5** |

Người trong dữ liệu không tránh robot, nên tỉ lệ va chạm cao hơn thực tế và chỉ dùng để so sánh.

**Ngưỡng của bộ né.** Các ngưỡng xác suất của bộ né V4 được chọn cho dự báo quá tự tin. Dùng nguyên với GST, robot phản ứng muộn và không chịu đổi bên.
Hai tham số được chọn trên 6 phiên train giữ riêng (366 cảnh), chênh với V4+:

| `caution` | `side_evidence` | Va chạm (điểm %) | Không kịp phản ứng (điểm %) | Quãng đường | Số lần dừng |
|---|---|---|---|---|---|
| 1,0 | 0,85 (như V4) | +2,7 [+0,5; +5,9] | +1,0 [0,0; +3,1] | +0,08 m | -0,13 |
| 0,7 | 0,85 | +2,2 [0,0; +4,6] | -1,0 [-2,0; 0,0] | -0,01 m | -0,01 |
| 0,5 | 0,85 | +1,4 [-0,8; +3,5] | -2,5 [-5,3; 0,0] | -0,10 m | +0,11 |
| 0,35 | 0,85 | +1,6 [-1,4; +5,2] | -5,5 [-8,1; -2,2] | -0,22 m | +0,31 |
| **0,5** | **0,58** | +1,1 [-1,1; +3,0] | -2,5 [-5,3; 0,0] | -0,10 m | +0,03 |

`caution` nhân các ngưỡng xung đột. `side_evidence` là xác suất cần có để đổi bên đã chọn. Giá trị nằm ở `GST` trong
[social.py](../ros2/dynamuhsim_navigation/dynamuhsim_control/social.py). Với giá trị của V4, mã mới cho kết quả trùng khít mã cũ ở cả 366 cảnh.

**Sáu cảnh của [SOCIAL_V4](SOCIAL_V4.md)**, người đi theo công thức, 24 seed (21 đến 44). "Đúng bên" là lệch hơn 5 cm về phía đối diện lúc gần nhất.
Khoảng cách tính từ tâm, trung bình / nhỏ nhất, mét.

| Cảnh | Đúng bên: V4 | GST | Khoảng cách: V4 | GST | GST trừ V4 [95 %] |
|---|---|---|---|---|---|
| Đứng đối diện 2 m, bước sang trái của robot | 24/24 | 24/24 | 0,92 / 0,89 | 0,98 / 0,92 | +6 cm [+5; +8] |
| Đứng đối diện 2 m, bước sang phải của robot | 24/24 | 24/24 | 0,90 / 0,87 | 0,97 / 0,91 | +7 cm [+5; +9] |
| Đi tới, né sang trái của robot | 20/24 | 21/24 | 0,81 / 0,58 | 0,92 / 0,59 | +11 cm [+6; +17] |
| Đi tới, né sang phải của robot | 22/24 | 16/24 | 0,79 / 0,63 | 0,70 / 0,54 | -10 cm [-14; -5] |
| Đi thẳng vào robot | - | - | 0,61 / 0,54 | 0,64 / 0,58 | +4 cm [+2; +5] |
| Đi cắt ngang, đúng bên là vòng sau lưng người | 18/24 | 21/24 | 0,86 / 0,80 | 0,93 / 0,58 | +6 cm [+1; +11] |

Khi người đi tới rồi né sang phải của robot, GST còn kém V4. `side_evidence` nâng từ 4/24 lên 16/24 nhưng chưa bằng.

**Node thật chạy thời gian thực** ([check_live_node.py](../ros2/mecanum_social_grid/test/check_live_node.py)), đầu vào như YOLO trên D435i 640×480 ở 15 Hz,
một người bước ra từ cửa và bị che 0,4 s: 14,8 lưới mỗi giây, tuổi lưới p95 103 ms, giữ cùng ID khi bị che, mạng dự báo sau 0,42 s (V4: 0,75 s).

Các profile cũ E0, E1, E2, V4, CV8, TUTR và IMM cho bản tin giống hệt từng byte so với nhánh gốc.

## Thời gian tính

Trên CPU i5-1340P, **không phải Jetson**. Cả mạng và lưới, p95 với 1, 4, 12 người: GST khoảng 5, 14 và 37 ms, V4 khoảng 4, 11 và 35 ms.
Phần lớn là vẽ lưới, trên Jetson việc này chạy trên GPU.
Cả node trên các phiên validation, p95: GST 17 ms, V4+ 14 ms, `near_far` 15 ms. Mạng GST có 67.269 tham số, file ONNX 0,5 MB.

## Chạy trên Jetson

```bash
bash setup_social.sh                                   # một lần, build cả engine TensorRT của GST và so với bản CPU
bash start_social_demo.sh --synthetic                  # không camera, không motor
bash start_social_demo.sh                              # camera thật, motor tắt
bash start_web_nav.sh                                  # Nav2 và website, GST là mặc định
bash start_web_nav.sh social_profile:=dual             # đối chứng bằng V4
ros2 topic echo /social/tracks --once                  # social_profile phải là gst
bash run_jetson_tests.sh                               # toàn bộ test trên Jetson, motor không chạy
```

`run_jetson_tests.sh` phát lại bag camera thật `~/bags/school_corridor_roundtrip` nếu có. Đây là bước kiểm đầu tiên với đúng camera D435i của robot.

## File kết quả

Trong [social_gst_eval](social_gst_eval):

| File | Nội dung |
|---|---|
| `data_audit.csv` | 228 bản ghi: số người, bước thời gian, tốc độ, khoảng trống, SHA-256 |
| `eth_ucy_sdd.csv`, `paper_protocol.csv` | Từng model, từng cảnh, từng nhóm, sai số ở mỗi 0,4 s |
| `thor_val.csv`, `thor_test.csv` | Mọi model của robot trên hai ngày THÖR-MAGNI, kèm khoảng tin cậy |
| [robot_validation_report.md](social_gst_eval/robot_validation_report.md) | Vòng kín, độ bền với nhiễu và mất khung, độ trễ |
| [robot_doorway_report.md](social_gst_eval/robot_doorway_report.md) | Như trên, robot chỉ thấy người trong 2,5 m |
| `six_scenes_24_seeds.csv` | Sáu cảnh mô phỏng, từng seed |
| `robot_fit.txt` | Hiệu chỉnh trên 6 phiên giữ riêng |

## Giới hạn

- Chưa có số đo nào từ camera của robot. Dữ liệu công khai đo bằng motion capture hoặc camera nhìn từ trên cao.
- Người trong dữ liệu không phản ứng với robot.
- Validation và test của THÖR-MAGNI đều quay trong một phòng, mỗi ngày 10 phiên.
- Người đi tới rồi né sang phải của robot: GST tới gần hơn V4 khoảng 10 cm. Bất định trung thực làm bộ né chờ lâu hơn mới tin người đã chọn bên.
- `near_far` ở đây là bản tại commit `5a35876`. Nhánh `feat/near-far-forecast` sau đó đã đổi ngưỡng bộ né (`6c092a4`) và báo cáo ít va chạm hơn. Bản mới chưa
  được so với GST, và các ngưỡng mới chưa được thử với dự báo của GST.
- Mỗi cảnh vòng kín chỉ chạy một seed. Tỉ lệ va chạm có sai số khoảng 4 điểm phần trăm.
- Engine TensorRT chưa được build. `setup_social.sh` so engine với bản CPU và dừng nếu lệch. Khi đó dùng tạm `social_profile:=dual`.
- Máy phát triển không có CUDA, nên chưa chạy qua node theo dõi LiDAR và YOLO thật.

## Chạy lại từ đầu

```bash
cd ros2/mecanum_social_grid/tools/benchmark             # cần PyTorch, onnx, onnxruntime
python ../ablation/thor_magni.py download               # đủ 52 phiên, khoảng 1 GB
python standard.py Social-Implicit DATA                 # chuẩn hóa và kiểm tra
for s in eth hotel univ zara1 zara2; do python train_gst.py DATA $s --seed 1; done
python score.py DATA Social-Implicit Social-STGCNN CrowdNav_Prediction_AttnGraph
python train_gst.py DATA robot --seed 1 --steps 3000 && python fit_gst.py DATA
python score_thor.py DATA Social-Implicit Social-STGCNN --split val
DYNAMUHSIM_CROWDNAV=CrowdNav_Prediction_AttnGraph python ../../test/check_benchmark.py
```
