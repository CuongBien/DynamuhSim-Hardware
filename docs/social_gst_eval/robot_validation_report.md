# Ablation dự báo người đi bộ

> **THÖR-MAGNI v2.0, cảm biến mô phỏng.** Quỹ đạo là của người thật, đo bằng motion capture. Vị trí robot, LiDAR và camera do chương trình sinh ra theo đặc tính của robot. Khoảng tin cậy lấy lại mẫu theo phiên ghi, vì các đoạn cùng phiên có chung người.

- Tập: **validation**, 40 lượt, manifest `thor_val` (SHA-256 `6dfa99637b0ef788…`)
- Code: nhánh `feat/social-gst`, commit `3b154d92ad87`; V4 chạy node của `9a2e09c`
- Máy: 13th Gen Intel(R) Core(TM) i5-1340P (x86_64), **không phải Jetson**, backend `cpu`
- Đầu vào của các bảng chính: `/perception/fused_objects` đã ghi trong bag, chỉ một lần
- Tạo lúc 2026-12-29 14:29:16+0700

Ngoặc vuông là khoảng tin cậy 95%, bootstrap theo lượt chạy. Dấu `-` nghĩa là không có dữ liệu hoặc chỉ có một lượt. Mọi định nghĩa nằm ở cuối báo cáo.

## Cấu hình

| Cấu hình | Nội dung | Model | SHA-256 |
|---|---|---|---|
| E3 | E2 + giảm ảnh hưởng đường thẳng | model/stgcnn.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced` |
| M0 | E3 với CV8 | không có trọng số | - |
| M4 | E3 với TUTR train lại | model/tutr_robust.onnx | `5df9efd6f95e0e86c98bcc5e9ed3a6d15307833efa4ac216726d7f137323adef` |
| V4 | Profile dual, node gốc 9a2e09c | model/stgcnn.onnx + model/stgcnn_eth.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced + 7feb9555f816412e6763563b4f7b747984865b566a28e87faf926c3d920ff4a5` |
| V4+ | V4 + ID, thời điểm đo thật và người mới | model/stgcnn.onnx + model/stgcnn_eth.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced + 7feb9555f816412e6763563b4f7b747984865b566a28e87faf926c3d920ff4a5` |
| NF | V4+ với mạng xa train trên THÖR-MAGNI, ngưỡng gần và xa | model/stgcnn.onnx + model/stgcnn_far.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced + d77c7506651e77bac12f76d675d02ee2038164928b6caf54e4d5b78815681063` |
| GST | V4+ với GST, dự báo từ 0,4 s sau khi thấy người | model/stgcnn.onnx + model/gst.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced + 911fc2cacd5a95f5ca5f6babdaa527fbfc86e5e27a7dac34c25c51f2c2b6ac76` |

E2 và E3 dùng chung dự báo vì chỉ khác nhau trong bộ chấm điểm MPPI. Khác biệt của chúng chỉ có thể thấy ở phần vòng kín.

V4, V4+, NF và GST dùng bộ né V4, các cấu hình khác dùng bộ né V3. Trong 1,2 s đầu, V4 và V4+ lấy đúng đường của Full52 nên sai số ở đây bằng cấu hình Full52 có cùng dữ liệu vào (E0 và E3). NF cũng vậy. GST chỉ khác ở người mới thấy từ 0,4 đến 0,7 s, vì nó dự báo họ bằng mạng sớm hơn. Báo cáo không chấm dự báo từ 1,2 đến 4,8 s, far_horizon.py làm việc đó.

## Sai số trên tập chung

45935 cửa sổ có vị trí chuẩn, bộ hợp nhất thấy người trong 23726. Mọi cấu hình đều có dự báo trong 20492 cửa sổ, bảng này chỉ tính trên đó. Đơn vị cm.

|  | ADE | FDE 0,4 s | FDE 0,8 s | FDE 1,2 s | P90 FDE 1,2 s |
|---|---|---|---|---|---|
| E3 | 26,4 [25,9; 27,2] | 17,2 [16,9; 17,6] | 30,8 [30,1; 31,6] | 47,5 [46,2; 49,1] | 91,9 [88,0; 96,8] |
| M0 | 30,5 [29,8; 31,4] | 20,4 [20,0; 20,9] | 35,0 [34,2; 36,1] | 54,1 [52,6; 56,0] | 104,8 [99,8; 110,0] |
| M4 | 26,3 [25,7; 27,0] | 17,1 [16,8; 17,5] | 30,5 [29,8; 31,3] | 47,1 [45,9; 48,6] | 98,5 [94,2; 103,1] |
| V4 | 26,6 [26,1; 27,3] | 17,4 [17,1; 17,8] | 31,0 [30,3; 31,8] | 47,9 [46,7; 49,4] | 92,7 [88,6; 96,8] |
| V4+ | 26,4 [25,9; 27,2] | 17,2 [16,9; 17,6] | 30,8 [30,1; 31,6] | 47,5 [46,2; 49,1] | 91,9 [88,0; 96,8] |
| NF | 26,4 [25,9; 27,2] | 17,2 [16,9; 17,6] | 30,8 [30,1; 31,6] | 47,5 [46,2; 49,1] | 91,9 [88,0; 96,8] |
| GST | 26,5 [25,9; 27,2] | 17,3 [16,9; 17,6] | 30,8 [30,1; 31,7] | 47,5 [46,3; 49,1] | 91,9 [88,0; 96,6] |

### Chênh lệch theo cặp

Âm nghĩa là cấu hình đứng trước có sai số nhỏ hơn. Khoảng tin cậy chứa 0 thì chưa kết luận được. Tập chung không chứa người chưa đủ lịch sử, nên tác dụng của E2 chỉ hiện ở hai cột người mới.

|  | ADE (cm) | FDE 1,2 s (cm) | ADE người mới (cm) | FDE 1,2 s người mới (cm) |
|---|---|---|---|---|
| M0 − E3 | 4,09 [3,84; 4,34] | 6,66 [6,17; 7,19] | 2,92 [2,42; 3,46] | 5,29 [4,34; 6,38] |
| V4+ − V4 | -0,20 [-0,30; -0,10] | -0,37 [-0,63; -0,11] | -28,21 [-33,23; -22,01] | -50,32 [-59,78; -38,69] |
| V4+ − E3 | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] |
| NF − V4+ | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] |
| GST − V4+ | 0,04 [-0,00; 0,08] | 0,06 [-0,01; 0,14] | -0,11 [-1,41; 1,33] | 0,01 [-1,89; 2,28] |
| GST − NF | 0,04 [-0,00; 0,08] | 0,06 [-0,01; 0,14] | -0,11 [-1,41; 1,33] | 0,01 [-1,89; 2,28] |
| GST − M0 | -4,06 [-4,32; -3,80] | -6,60 [-7,15; -6,09] | -3,03 [-4,24; -1,42] | -5,28 [-7,44; -2,59] |

### Theo chuyển động

Người mới tính trên tập đủ: cấu hình không có dự báo được chấm như người đứng yên. Các nhóm khác tính trên tập chung.

| ADE (cm) | Đi thẳng (8791 cửa sổ, 10 lượt) | Rẽ ≥ 45° (1401 cửa sổ, 10 lượt) | Dừng (1234 cửa sổ, 10 lượt) | Người mới (1952 cửa sổ, 10 lượt) |
|---|---|---|---|---|
| E3 | 21,0 [20,1; 21,8] | 47,0 [41,8; 52,9] | 38,5 [34,7; 42,2] | 39,5 [33,5; 47,1] |
| M0 | 23,3 [22,6; 24,0] | 53,0 [46,7; 59,5] | 48,8 [44,3; 53,0] | 42,4 [36,7; 49,9] |
| M4 | 21,2 [20,5; 22,0] | 47,8 [42,3; 53,9] | 38,9 [35,0; 42,9] | 39,8 [34,2; 46,9] |
| V4 | 21,3 [20,5; 22,2] | 46,8 [41,3; 52,8] | 37,5 [33,9; 41,0] | 67,7 [59,9; 74,2] |
| V4+ | 21,0 [20,1; 21,8] | 47,0 [41,8; 52,9] | 38,5 [34,7; 42,2] | 39,5 [33,5; 47,1] |
| NF | 21,0 [20,1; 21,8] | 47,0 [41,8; 52,9] | 38,5 [34,7; 42,2] | 39,5 [33,5; 47,1] |
| GST | 21,0 [20,2; 21,8] | 47,1 [41,8; 53,0] | 38,4 [34,7; 42,1] | 39,4 [32,9; 48,2] |

| FDE 1,2 s (cm) | Đi thẳng (8791 cửa sổ, 10 lượt) | Rẽ ≥ 45° (1401 cửa sổ, 10 lượt) | Dừng (1234 cửa sổ, 10 lượt) | Người mới (1952 cửa sổ, 10 lượt) |
|---|---|---|---|---|
| E3 | 35,5 [34,0; 36,9] | 93,6 [82,4; 106,4] | 70,2 [62,3; 78,0] | 71,2 [59,7; 85,6] |
| M0 | 38,8 [37,8; 40,1] | 103,9 [90,9; 118,2] | 89,1 [80,3; 97,6] | 76,5 [65,5; 90,5] |
| M4 | 36,0 [34,7; 37,2] | 93,9 [82,6; 107,7] | 69,3 [60,9; 78,1] | 71,7 [61,0; 85,4] |
| V4 | 36,1 [34,6; 37,7] | 92,9 [81,1; 105,7] | 68,3 [61,2; 75,2] | 121,6 [107,2; 134,2] |
| V4+ | 35,5 [34,0; 36,9] | 93,6 [82,4; 106,4] | 70,2 [62,3; 78,0] | 71,2 [59,7; 85,6] |
| NF | 35,5 [34,0; 36,9] | 93,6 [82,4; 106,4] | 70,2 [62,3; 78,0] | 71,2 [59,7; 85,6] |
| GST | 35,5 [34,1; 36,9] | 93,7 [82,6; 106,4] | 70,2 [62,4; 77,8] | 71,3 [58,9; 87,6] |

| P90 FDE 1,2 s (cm) | Đi thẳng (8791 cửa sổ, 10 lượt) | Rẽ ≥ 45° (1401 cửa sổ, 10 lượt) | Dừng (1234 cửa sổ, 10 lượt) | Người mới (1952 cửa sổ, 10 lượt) |
|---|---|---|---|---|
| E3 | 63,9 [60,9; 67,0] | 156,8 [127,2; 181,8] | 121,7 [109,2; 134,7] | 153,6 [116,8; 170,5] |
| M0 | 70,6 [67,8; 73,3] | 173,3 [141,6; 205,7] | 144,9 [131,5; 158,2] | 156,6 [134,3; 173,1] |
| M4 | 66,2 [63,7; 69,6] | 155,2 [134,1; 181,7] | 133,9 [121,3; 142,3] | 153,5 [124,0; 170,0] |
| V4 | 64,9 [61,3; 68,3] | 155,1 [126,4; 183,8] | 120,6 [108,4; 132,6] | 187,3 [174,6; 194,2] |
| V4+ | 63,9 [60,9; 67,0] | 156,8 [127,2; 181,8] | 121,7 [109,2; 134,7] | 153,6 [116,8; 170,5] |
| NF | 63,9 [60,9; 67,0] | 156,8 [127,2; 181,8] | 121,7 [109,2; 134,7] | 153,6 [116,8; 170,5] |
| GST | 64,0 [61,1; 66,8] | 158,7 [127,9; 185,1] | 121,5 [109,4; 134,5] | 152,1 [117,0; 168,4] |

## Không có dự báo

Trên 23726 cửa sổ bộ hợp nhất thấy người.

|  | Tổng (%) | Chưa đủ lịch sử, giữ đứng yên (%) | Không có người trong đầu ra (%) | Tin bị node từ chối |
|---|---|---|---|---|
| E3 | 6,3 [4,9; 7,8] | 2,7 [2,0; 3,5] | 3,6 [2,8; 4,4] | 361 |
| M0 | 6,3 [4,9; 7,8] | 2,7 [2,0; 3,5] | 3,6 [2,8; 4,4] | 361 |
| M4 | 6,3 [4,9; 7,8] | 2,7 [2,0; 3,5] | 3,6 [2,8; 4,4] | 361 |
| V4 | 9,5 [7,6; 11,3] | 9,5 [7,6; 11,3] | 0,0 [0,0; 0,0] | 361 |
| V4+ | 6,3 [4,9; 7,8] | 2,7 [2,0; 3,5] | 3,6 [2,8; 4,4] | 361 |
| NF | 6,3 [4,9; 7,8] | 2,7 [2,0; 3,5] | 3,6 [2,8; 4,4] | 361 |
| GST | 5,7 [4,4; 7,1] | 2,2 [1,6; 2,8] | 3,6 [2,8; 4,4] | 361 |

## Theo dõi và độ ổn định

|  | Đổi ID mỗi lượt | Chờ dự báo đầu tiên (s) | Không kịp có dự báo (%) | Chờ đủ lịch sử (s) | Không kịp đủ lịch sử (%) | Độ nhảy (cm) | Độ nhảy P95 (cm) | Khung bị rớt (%) |
|---|---|---|---|---|---|---|---|---|
| E3 | 1,95 [1,40; 2,50] | 0,12 [0,10; 0,15] | 1,3 [0,0; 2,6] | 0,58 [0,54; 0,62] | 3,5 [1,8; 5,0] | 9,5 [9,2; 9,9] | 23,5 [22,6; 24,2] | 3,99 [3,05; 4,89] |
| M0 | 1,95 [1,40; 2,50] | 0,12 [0,10; 0,15] | 1,3 [0,0; 2,6] | 0,58 [0,54; 0,62] | 3,5 [1,8; 5,0] | 6,1 [5,9; 6,3] | 14,2 [13,6; 14,8] | 3,99 [3,05; 4,89] |
| M4 | 1,95 [1,40; 2,50] | 0,12 [0,10; 0,15] | 1,3 [0,0; 2,6] | 0,58 [0,54; 0,62] | 3,5 [1,8; 5,0] | 10,0 [9,7; 10,3] | 27,2 [26,7; 28,0] | 3,99 [3,05; 4,89] |
| V4 | 4,78 [3,30; 6,30] | 0,60 [0,55; 0,64] | 3,0 [0,9; 5,7] | 0,60 [0,55; 0,64] | 3,0 [0,9; 5,7] | 9,8 [9,5; 10,2] | 23,7 [23,0; 24,3] | 3,99 [3,05; 4,89] |
| V4+ | 1,95 [1,40; 2,50] | 0,12 [0,10; 0,15] | 1,3 [0,0; 2,6] | 0,58 [0,54; 0,62] | 3,5 [1,8; 5,0] | 9,5 [9,2; 9,9] | 23,5 [22,6; 24,2] | 3,99 [3,05; 4,89] |
| NF | 1,95 [1,40; 2,50] | 0,12 [0,10; 0,15] | 1,3 [0,0; 2,6] | 0,58 [0,54; 0,62] | 3,5 [1,8; 5,0] | 9,5 [9,2; 9,9] | 23,5 [22,6; 24,2] | 3,99 [3,05; 4,89] |
| GST | 1,95 [1,40; 2,50] | 0,09 [0,06; 0,12] | 1,3 [0,0; 2,6] | 0,29 [0,24; 0,32] | 3,0 [1,3; 4,7] | 9,5 [9,2; 9,9] | 23,4 [22,6; 24,2] | 3,99 [3,05; 4,89] |

## Với lịch sử từ vị trí chuẩn

Tách lỗi của cảm biến, bộ theo dõi và bộ hợp nhất khỏi lỗi của model. Cùng 20004 cửa sổ cho mọi ô. Cột giảm dương nghĩa là lịch sử chuẩn cho sai số nhỏ hơn.

| FDE 1,2 s | Tất cả: hợp nhất (cm) | Tất cả: chuẩn (cm) | Tất cả: giảm (%) | Đi thẳng: hợp nhất (cm) | Đi thẳng: chuẩn (cm) | Đi thẳng: giảm (%) | Rẽ ≥ 45°: hợp nhất (cm) | Rẽ ≥ 45°: chuẩn (cm) | Rẽ ≥ 45°: giảm (%) |
|---|---|---|---|---|---|---|---|---|---|
| E3 | 48,3 [47,3; 49,4] | 37,9 [37,0; 39,0] | 21,4 [19,8; 22,7] | 36,2 [34,7; 37,7] | 27,6 [26,1; 28,9] | 23,9 [21,8; 26,1] | 98,7 [87,6; 111,2] | 89,0 [78,4; 100,9] | 9,8 [6,6; 12,4] |
| M4 | 47,4 [46,4; 48,6] | 36,2 [35,2; 37,2] | 23,7 [22,3; 24,9] | 36,5 [35,2; 37,7] | 25,8 [24,7; 26,9] | 29,2 [27,7; 30,6] | 95,6 [84,6; 108,7] | 83,2 [72,7; 95,6] | 13,0 [9,9; 15,8] |
| GST | 48,3 [47,4; 49,4] | 37,9 [37,0; 39,0] | 21,5 [19,9; 22,8] | 36,3 [34,7; 37,8] | 27,6 [26,1; 28,9] | 24,0 [22,0; 26,1] | 98,9 [87,6; 111,5] | 89,1 [78,4; 100,9] | 9,9 [6,6; 12,7] |

## Thời gian và bộ nhớ

> Đo trên máy này, **không phải Jetson**. Chỉ dùng để so sánh thô giữa các model.

|  | Suy luận P50 (ms) | Suy luận P95 (ms) | Node P50 (ms) | Node P95 (ms) | Tuổi lưới P50 (ms) | Tuổi lưới P95 (ms) | RAM cao nhất (MiB) | Nạp model (MiB) |
|---|---|---|---|---|---|---|---|---|
| E3 | 0,22 | 0,46 | 1,61 | 2,68 | 133 | 149 | 147 | 39 |
| M0 | 0,02 | 0,04 | 1,40 | 2,46 | 133 | 149 | 125 | 18 |
| M4 | 2,15 | 3,42 | 3,28 | 5,02 | 135 | 151 | 156 | 46 |
| V4 | 0,65 | 1,12 | 9,75 | 16,78 | 142 | 160 | 180 | 40 |
| V4+ | 0,63 | 1,05 | 7,65 | 14,18 | 139 | 156 | 174 | 40 |
| NF | 0,62 | 1,05 | 7,19 | 14,72 | 139 | 157 | 174 | 40 |
| GST | 1,96 | 3,44 | 9,85 | 17,12 | 142 | 159 | 181 | 47 |

## Vòng kín

153 cảnh mỗi cấu hình, 91 cảnh có xung đột thật, 55 cảnh không có. Kiểu lái `mecanum`. Khi không có ai, robot ảo có độ giật 27,2 m/s³ và đi 2,64 m trong 6 s.

|  | Va chạm (% số cảnh) | Khoảng hở nhỏ nhất (cm) | P10 khoảng hở (cm) | Bỏ sót xung đột (%) | Phản ứng sớm (s) | Nhường nhầm (%) | Độ giật (m/s³) | Số lần dừng mỗi cảnh | Quãng đường 6 s (m) |
|---|---|---|---|---|---|---|---|---|---|
| E3 | 30,7 [24,2; 38,1] | 2,3 [-3,5; 8,1] | -30,0 [-30,0; -25,5] | 18,7 [9,3; 29,3] | 1,94 [1,67; 2,23] | 83,6 [73,5; 93,0] | 30,7 [29,7; 31,6] | 0,35 [0,26; 0,45] | 2,18 [2,10; 2,25] |
| M0 | 32,7 [23,7; 42,6] | -0,4 [-5,3; 4,9] | -30,0 [-30,0; -29,9] | 19,8 [9,4; 31,6] | 1,93 [1,64; 2,27] | 81,8 [73,1; 90,4] | 29,8 [29,1; 30,6] | 0,41 [0,31; 0,54] | 2,20 [2,14; 2,26] |
| M4 | 30,7 [21,9; 40,8] | 0,9 [-4,8; 7,1] | -30,0 [-30,0; -24,9] | 19,8 [9,4; 31,6] | 1,93 [1,64; 2,26] | 83,6 [73,5; 93,0] | 30,6 [30,0; 31,2] | 0,39 [0,25; 0,54] | 2,19 [2,11; 2,25] |
| V4 | 36,6 [29,3; 46,4] | -1,8 [-6,9; 2,9] | -30,0 [-30,0; -30,0] | 23,1 [14,6; 32,0] | 2,02 [1,75; 2,31] | 87,3 [76,5; 97,5] | 30,4 [29,4; 31,4] | 0,23 [0,14; 0,32] | 2,35 [2,28; 2,41] |
| V4+ | 34,6 [28,8; 42,5] | 0,1 [-5,4; 5,2] | -30,0 [-30,0; -27,7] | 17,6 [8,5; 27,9] | 2,00 [1,76; 2,24] | 89,1 [78,0; 100,0] | 30,4 [29,4; 31,4] | 0,20 [0,13; 0,27] | 2,35 [2,29; 2,41] |
| NF | 35,3 [29,8; 41,4] | -1,0 [-6,9; 4,4] | -30,0 [-30,0; -28,7] | 19,8 [9,8; 31,0] | 1,44 [1,25; 1,59] | 61,8 [46,4; 79,2] | 29,6 [29,0; 30,2] | 0,05 [0,01; 0,08] | 2,42 [2,35; 2,48] |
| GST | 34,6 [28,6; 42,2] | 1,6 [-5,0; 8,3] | -30,0 [-30,0; -28,5] | 15,4 [5,8; 26,1] | 2,12 [1,80; 2,52] | 90,9 [82,6; 100,0] | 31,3 [30,5; 32,2] | 0,39 [0,25; 0,54] | 2,22 [2,15; 2,28] |

## Độ bền

Nhiễu cộng vào vị trí của `/perception/tracked_objects` và `/perception/human_detections`, mất khung bỏ cả tin của từng cảm biến. Sau đó chạy lại đúng `SensorFusion` của robot. Seed 0. Mỗi dòng dùng tập chung của các cấu hình trong bảng ở điều kiện đó.

| ADE (cm) | Cửa sổ chung | E3 | M4 | V4 | V4+ | NF | GST |
|---|---|---|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 20492 | 26,4 [25,9; 27,2] | 26,3 [25,7; 27,0] | 26,6 [26,1; 27,3] | 26,4 [25,9; 27,2] | 26,4 [25,9; 27,2] | 26,5 [25,9; 27,2] |
| nhiễu 0 cm, mất 10% | 20506 | 27,0 [26,4; 27,8] | 26,8 [26,2; 27,5] | 27,2 [26,6; 27,9] | 27,0 [26,4; 27,8] | 27,0 [26,4; 27,8] | 27,1 [26,5; 27,8] |
| nhiễu 0 cm, mất 30% | 19759 | 28,0 [27,4; 28,8] | 27,6 [27,0; 28,4] | 28,4 [27,8; 29,2] | 28,0 [27,4; 28,8] | 28,0 [27,4; 28,8] | 28,1 [27,4; 28,8] |
| nhiễu 5 cm, mất 0% | 20340 | 29,4 [29,0; 30,0] | 28,7 [28,3; 29,3] | 29,8 [29,3; 30,3] | 29,4 [29,0; 30,0] | 29,4 [29,0; 30,0] | 29,5 [29,0; 30,0] |
| nhiễu 5 cm, mất 10% | 20215 | 30,0 [29,6; 30,5] | 29,2 [28,8; 29,8] | 30,2 [29,8; 30,8] | 30,0 [29,6; 30,5] | 30,0 [29,6; 30,5] | 30,0 [29,6; 30,5] |
| nhiễu 5 cm, mất 30% | 19403 | 31,1 [30,5; 31,8] | 30,2 [29,7; 30,9] | 31,3 [30,6; 32,0] | 31,1 [30,5; 31,8] | 31,1 [30,5; 31,8] | 31,1 [30,5; 31,8] |
| nhiễu 10 cm, mất 0% | 19186 | 34,0 [33,5; 34,7] | 33,2 [32,7; 33,8] | 34,1 [33,5; 34,7] | 34,0 [33,5; 34,7] | 34,0 [33,5; 34,7] | 34,0 [33,5; 34,6] |
| nhiễu 10 cm, mất 10% | 18607 | 34,9 [34,2; 35,5] | 33,8 [33,2; 34,5] | 34,9 [34,3; 35,5] | 34,9 [34,2; 35,5] | 34,9 [34,2; 35,5] | 34,8 [34,1; 35,5] |
| nhiễu 10 cm, mất 30% | 16941 | 36,6 [36,1; 37,2] | 35,5 [34,9; 36,1] | 36,8 [36,3; 37,4] | 36,6 [36,1; 37,2] | 36,6 [36,1; 37,2] | 36,7 [36,1; 37,2] |

| FDE 1,2 s (cm) | Cửa sổ chung | E3 | M4 | V4 | V4+ | NF | GST |
|---|---|---|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 20492 | 47,5 [46,2; 49,1] | 47,1 [45,9; 48,6] | 47,9 [46,7; 49,4] | 47,5 [46,2; 49,1] | 47,5 [46,2; 49,1] | 47,5 [46,3; 49,1] |
| nhiễu 0 cm, mất 10% | 20506 | 48,4 [47,0; 49,9] | 47,9 [46,7; 49,4] | 48,7 [47,5; 50,2] | 48,4 [47,0; 49,9] | 48,4 [47,0; 49,9] | 48,4 [47,1; 49,9] |
| nhiễu 0 cm, mất 30% | 19759 | 49,7 [48,6; 51,2] | 48,9 [47,8; 50,3] | 50,3 [49,1; 51,8] | 49,7 [48,6; 51,2] | 49,7 [48,6; 51,2] | 49,7 [48,6; 51,2] |
| nhiễu 5 cm, mất 0% | 20340 | 51,5 [50,5; 52,8] | 50,2 [49,2; 51,6] | 52,2 [51,2; 53,4] | 51,5 [50,5; 52,8] | 51,5 [50,5; 52,8] | 51,6 [50,5; 52,8] |
| nhiễu 5 cm, mất 10% | 20215 | 52,2 [51,2; 53,4] | 50,9 [50,0; 52,1] | 52,6 [51,7; 53,8] | 52,2 [51,2; 53,4] | 52,2 [51,2; 53,4] | 52,3 [51,3; 53,4] |
| nhiễu 5 cm, mất 30% | 19403 | 53,4 [52,2; 54,8] | 52,0 [50,9; 53,3] | 53,8 [52,6; 55,2] | 53,4 [52,2; 54,8] | 53,4 [52,2; 54,8] | 53,5 [52,3; 54,8] |
| nhiễu 10 cm, mất 0% | 19186 | 57,2 [56,0; 58,6] | 55,7 [54,7; 57,2] | 57,3 [56,2; 58,6] | 57,2 [56,0; 58,6] | 57,2 [56,0; 58,6] | 57,2 [56,0; 58,6] |
| nhiễu 10 cm, mất 10% | 18607 | 58,2 [56,7; 59,6] | 56,4 [55,2; 57,9] | 58,3 [57,1; 59,6] | 58,2 [56,7; 59,6] | 58,2 [56,7; 59,6] | 58,1 [56,7; 59,6] |
| nhiễu 10 cm, mất 30% | 16941 | 60,6 [59,6; 61,6] | 58,6 [57,4; 59,8] | 60,9 [59,9; 62,0] | 60,6 [59,6; 61,6] | 60,6 [59,6; 61,6] | 60,6 [59,6; 61,6] |

| Không có dự báo (%) | Cửa sổ chung | E3 | M4 | V4 | V4+ | NF | GST |
|---|---|---|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 20492 | 6,3 [4,9; 7,8] | 6,3 [4,9; 7,8] | 9,5 [7,6; 11,3] | 6,3 [4,9; 7,8] | 6,3 [4,9; 7,8] | 5,7 [4,4; 7,1] |
| nhiễu 0 cm, mất 10% | 20506 | 6,7 [5,1; 8,4] | 6,7 [5,1; 8,4] | 9,4 [7,6; 11,3] | 6,7 [5,1; 8,4] | 6,7 [5,1; 8,4] | 6,1 [4,6; 7,7] |
| nhiễu 0 cm, mất 30% | 19759 | 9,5 [7,7; 11,2] | 9,5 [7,7; 11,2] | 12,0 [9,5; 14,1] | 9,5 [7,7; 11,2] | 9,5 [7,7; 11,2] | 8,5 [6,8; 10,0] |
| nhiễu 5 cm, mất 0% | 20340 | 6,7 [5,2; 8,1] | 6,7 [5,2; 8,1] | 10,6 [8,5; 12,6] | 6,7 [5,2; 8,1] | 6,7 [5,2; 8,1] | 6,0 [4,7; 7,4] |
| nhiễu 5 cm, mất 10% | 20215 | 7,0 [5,5; 8,4] | 7,0 [5,5; 8,4] | 10,9 [8,7; 12,9] | 7,0 [5,5; 8,4] | 7,0 [5,5; 8,4] | 6,4 [5,0; 7,8] |
| nhiễu 5 cm, mất 30% | 19403 | 9,7 [7,8; 11,6] | 9,7 [7,8; 11,6] | 13,6 [11,1; 15,9] | 9,7 [7,8; 11,6] | 9,7 [7,8; 11,6] | 8,6 [6,8; 10,3] |
| nhiễu 10 cm, mất 0% | 19186 | 8,0 [6,2; 9,9] | 8,0 [6,2; 9,9] | 15,8 [13,7; 17,9] | 8,0 [6,2; 9,9] | 8,0 [6,2; 9,9] | 7,2 [5,6; 9,0] |
| nhiễu 10 cm, mất 10% | 18607 | 8,1 [6,5; 9,8] | 8,1 [6,6; 9,8] | 18,1 [15,9; 20,2] | 8,1 [6,5; 9,8] | 8,1 [6,5; 9,8] | 7,3 [5,8; 8,9] |
| nhiễu 10 cm, mất 30% | 16941 | 10,5 [8,7; 12,4] | 10,5 [8,7; 12,4] | 24,8 [22,7; 27,1] | 10,5 [8,7; 12,4] | 10,5 [8,7; 12,4] | 9,2 [7,5; 10,8] |

| Đổi ID mỗi lượt | Cửa sổ chung | E3 | M4 | V4 | V4+ | NF | GST |
|---|---|---|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 20492 | 1,95 [1,40; 2,50] | 1,95 [1,40; 2,50] | 4,78 [3,30; 6,30] | 1,95 [1,40; 2,50] | 1,95 [1,40; 2,50] | 1,95 [1,40; 2,50] |
| nhiễu 0 cm, mất 10% | 20506 | 1,85 [1,27; 2,42] | 1,85 [1,27; 2,42] | 4,22 [3,10; 5,45] | 1,85 [1,27; 2,42] | 1,85 [1,27; 2,42] | 1,85 [1,27; 2,42] |
| nhiễu 0 cm, mất 30% | 19759 | 1,68 [1,02; 2,38] | 1,68 [1,02; 2,38] | 4,85 [3,73; 5,90] | 1,68 [1,02; 2,38] | 1,68 [1,02; 2,38] | 1,68 [1,02; 2,38] |
| nhiễu 5 cm, mất 0% | 20340 | 2,20 [1,60; 2,77] | 2,20 [1,60; 2,77] | 5,72 [3,95; 7,75] | 2,20 [1,60; 2,77] | 2,20 [1,60; 2,77] | 2,20 [1,60; 2,77] |
| nhiễu 5 cm, mất 10% | 20215 | 1,77 [1,35; 2,15] | 1,82 [1,38; 2,25] | 5,40 [4,22; 6,72] | 1,77 [1,35; 2,15] | 1,77 [1,35; 2,15] | 1,77 [1,35; 2,15] |
| nhiễu 5 cm, mất 30% | 19403 | 2,05 [1,43; 2,80] | 2,10 [1,48; 2,85] | 6,28 [5,25; 7,53] | 2,05 [1,43; 2,80] | 2,05 [1,43; 2,80] | 2,05 [1,43; 2,80] |
| nhiễu 10 cm, mất 0% | 19186 | 3,17 [2,45; 3,90] | 3,17 [2,45; 3,90] | 9,15 [7,55; 10,95] | 3,17 [2,45; 3,90] | 3,17 [2,45; 3,90] | 3,12 [2,40; 3,88] |
| nhiễu 10 cm, mất 10% | 18607 | 2,65 [2,00; 3,35] | 2,65 [2,00; 3,35] | 11,22 [9,55; 13,18] | 2,65 [2,00; 3,35] | 2,65 [2,00; 3,35] | 2,65 [2,00; 3,35] |
| nhiễu 10 cm, mất 30% | 16941 | 2,60 [2,10; 3,15] | 2,55 [2,05; 3,12] | 14,45 [12,65; 16,52] | 2,60 [2,10; 3,15] | 2,60 [2,10; 3,15] | 2,60 [2,10; 3,15] |

Kiểm tra phần chạy lại: khi không thêm nhiễu, bộ hợp nhất offline lệch bản ghi tối đa 0,00 cm (P95 của lượt xấu nhất) và thiếu 0,00% số người.

## Giới hạn

- Người trong bag không phản ứng với robot ảo. Vòng kín cho thấy bộ lập kế hoạch dùng dự báo ra sao, không thay cho thử nghiệm thật.
- Vòng kín không có tường hay vật cản, robot theo lệnh vận tốc tuyệt đối. Tình huống lối hẹp vì vậy dễ hơn thực tế.
- Nhiễu và mất khung được thêm sau bộ theo dõi LiDAR và bộ phát hiện người, không phải vào tia quét hay ảnh.
- Sai số của vị trí chuẩn nằm trong mọi số liệu ở trên.
- Manifest được chốt khi còn thiếu: doi_dau: 2 lượt, cần ít nhất 10; cat_ngang: 1 lượt, cần ít nhất 10; dung_giua_duong: 1 lượt, cần ít nhất 10; che_khuat: 0 lượt, cần ít nhất 10; hai_nguoi_cat_nhau: 0 lượt, cần ít nhất 10; loi_hep: 0 lượt, cần ít nhất 10; doi_dau: tập train, test không có lượt nào; cat_ngang: tập train, test không có lượt nào; re_vao: tập train, test không có lượt nào; re_ra: tập train, test không có lượt nào; dung_giua_duong: tập train, test không có lượt nào

## Định nghĩa

- **cửa sổ**: Một người tại một thời điểm t. t lấy từ mốc của /perception/fused_objects đã ghi, cách nhau ít nhất 55 ms, không phụ thuộc model. Vị trí chuẩn phải phủ từ t − 0,4 s đến t + 1,2 s và không trống quá 0,5 s.
- **ghép người**: Tại t, vị trí của từng cấu hình được ghép với vị trí chuẩn theo tổng khoảng cách nhỏ nhất, tối đa 0,6 m. Dùng dự báo mới nhất không quá 0,6 s, đúng giới hạn tuổi lưới của MPPI. Nếu dự báo có mốc cũ hơn t thì đọc đúng thời điểm trên đường dự báo; đoạn vượt 1,2 s kéo dài theo bước cuối.
- **tập chung**: Các cửa sổ mà mọi cấu hình trong bảng đều có dự báo. ADE và FDE chính tính trên tập này.
- **tập đủ**: Các cửa sổ mà mọi cấu hình đều biết vị trí người. Cấu hình không có dự báo được chấm như người đứng yên, vì đó là thứ node ghi lên lưới. Dùng cho người mới.
- **không có dự báo**: Số cửa sổ bộ hợp nhất thấy người nhưng cấu hình không có đường dự báo: chưa đủ lịch sử (node giữ người đứng yên) hoặc không có người đó trong đầu ra.
- **ADE**: Trung bình khoảng cách giữa dự báo và vị trí chuẩn ở 12 mốc 0,1 đến 1,2 s.
- **FDE**: Khoảng cách đó tại đúng 0,4, 0,8 hoặc 1,2 s. P90 FDE là phân vị 90 trên các cửa sổ.
- **đi thẳng**: Vận tốc chuẩn trong 0,4 s trước t và trong đoạn 0,8 đến 1,2 s sau t đều từ 0,3 m/s, lệch hướng tối đa 15°.
- **rẽ**: Như trên, lệch hướng từ 45° trở lên.
- **dừng**: Trước t từ 0,3 m/s, đoạn 0,8 đến 1,2 s sau t dưới 0,15 m/s.
- **người mới**: Trong 0,8 s đầu từ khi bộ hợp nhất thấy người. Nhóm này chồng lên các nhóm chuyển động.
- **đổi ID**: Số lần ID của cùng một người thật thay đổi, khi hai lần thấy cách nhau không quá 2 s. ID cũ được giữ chừng nào nó còn trong đầu ra và cách người đó không quá 0,6 m, như CLEAR-MOT.
- **thời gian chờ**: Từ lúc bộ hợp nhất thấy người đến cửa sổ đầu tiên có dự báo bất kỳ, và có dự báo của model (đủ 8 mốc lịch sử). Người đi khỏi trước khi có dự báo được đếm riêng.
- **khung bị rớt**: Tin của bộ hợp nhất cách lưới trước ít nhất 55 ms mà node không phát lưới nào cho nó: bị từ chối, quá cũ hoặc bị tin mới hơn chen qua. Tin cách dưới 55 ms bị node bỏ qua có chủ ý nên không tính.
- **độ nhảy**: Khoảng cách trung bình giữa hai dự báo liên tiếp của một người (cách nhau không quá 0,3 s) tại cùng thời điểm tương lai. Chỉ tính cặp cửa sổ thuộc tập chung.
- **suy luận**: Thời gian gọi model cho mọi người trong một khung, đo khi chạy riêng từng cấu hình.
- **tuổi lưới**: Từ mốc đo đến lúc lưới sẵn sàng: độ trễ nhận trong bag cộng thời gian xử lý của node trên máy chạy công cụ.
- **RAM**: RSS cao nhất của tiến trình (gồm Python, ROS và dữ liệu phát lại), và phần tăng thêm khi nạp model.
- **cảnh vòng kín**: Robot ảo bắt đầu tại vị trí robot trong bag, chạy thẳng tới trước bằng MPPI thật trong 6 s. Người đi đúng quỹ đạo chuẩn và không phản ứng với robot. Không có vật cản tĩnh. Lưới được phát đúng thời điểm ghi trong bag.
- **xung đột thật**: Nếu robot chạy như khi không có ai thì tâm robot sẽ cách người dưới 0,65 m. Cảnh có khoảng cách này từ 0,65 đến 0,73 m không tính vào hai tỉ lệ dưới.
- **khoảng hở nhỏ nhất**: Trong cảnh có xung đột thật: khoảng cách nhỏ nhất từ mép thân robot đến vòng tròn bán kính 0,30 m quanh người. Số âm nghĩa là đã lấn vào vòng tròn, kể cả khi robot đã dừng và người trong bag đi xuyên qua nó.
- **va chạm**: Mép thân robot lấn vào vòng tròn bán kính 0,30 m quanh người trong lúc robot còn chạy từ 0,05 m/s. Người trong bag đi xuyên qua robot đã dừng thì không tính. Tính trên mọi cảnh.
- **bỏ sót xung đột**: Cảnh có xung đột thật mà robot chưa ra quyết định YIELD, STOP, LEFT hoặc RIGHT nào trước thời điểm lẽ ra vào vùng 0,65 m.
- **phản ứng sớm**: Trong các cảnh có xung đột và không bị bỏ sót: từ quyết định đầu tiên đến lúc lẽ ra vào vùng 0,65 m.
- **nhường nhầm**: Cảnh không có xung đột (luôn cách từ 0,73 m) mà robot vẫn ra một trong bốn quyết định trên.
- **độ giật**: RMS của đạo hàm bậc hai vận tốc lệnh (vx, vy) ở 20 Hz, trước velocity_smoother.
- **quãng đường**: Robot ảo tiến được bao xa theo tuyến trong 6 s. Càng gần quãng đường khi không có người thì càng ít bị cản.
- **số lần dừng**: Số lần tốc độ xuống dưới 0,05 m/s sau khi đã từ 0,10 m/s trở lên.
- **lần phát lại**: Mỗi lượt được phát lại theo thời gian thực bằng ros2 bag play --clock qua đúng bộ theo dõi LiDAR và bộ hợp nhất của robot, chỉ từ /tf, /tf_static, /scan và /perception/human_detections. Mỗi lần phát là một chuỗi riêng cho mọi cấu hình. Các bảng chính gộp mọi lần phát. Dao động là hiệu giữa lần cao nhất và lần thấp nhất.
- **lịch sử chuẩn**: Cùng mốc thời gian, nhưng mọi người nằm đúng ở vị trí chuẩn, mỗi người một ID. Chỉ tính cửa sổ mà mọi cấu hình có đủ 8 mốc lịch sử ở cả hai nguồn. Sai số còn lại là của model và của chính vị trí chuẩn.
- **KTC 95%**: Bootstrap phân vị: lấy lại mẫu cả lượt chạy, giữ mọi cửa sổ và mọi lần phát lại của lượt đó. Chỉ có khi còn từ 2 lượt.
