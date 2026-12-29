# Ablation dự báo người đi bộ

> **THÖR-MAGNI v2.0, cảm biến mô phỏng.** Quỹ đạo là của người thật, đo bằng motion capture. Vị trí robot, LiDAR và camera do chương trình sinh ra theo đặc tính của robot. Khoảng tin cậy lấy lại mẫu theo phiên ghi, vì các đoạn cùng phiên có chung người.

- Tập: **validation**, 40 lượt, manifest `thor_val` (SHA-256 `10d73872aad01383…`)
- Code: nhánh `feat/social-gst`, commit `3b154d92ad87`; 
- Máy: 13th Gen Intel(R) Core(TM) i5-1340P (x86_64), **không phải Jetson**, backend `cpu`
- Đầu vào của các bảng chính: `/perception/fused_objects` đã ghi trong bag, chỉ một lần
- Tạo lúc 2026-12-29 14:32:11+0700

Ngoặc vuông là khoảng tin cậy 95%, bootstrap theo lượt chạy. Dấu `-` nghĩa là không có dữ liệu hoặc chỉ có một lượt. Mọi định nghĩa nằm ở cuối báo cáo.

## Cấu hình

| Cấu hình | Nội dung | Model | SHA-256 |
|---|---|---|---|
| M0 | E3 với CV8 | không có trọng số | - |
| V4+ | V4 + ID, thời điểm đo thật và người mới | model/stgcnn.onnx + model/stgcnn_eth.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced + 7feb9555f816412e6763563b4f7b747984865b566a28e87faf926c3d920ff4a5` |
| NF | V4+ với mạng xa train trên THÖR-MAGNI, ngưỡng gần và xa | model/stgcnn.onnx + model/stgcnn_far.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced + d77c7506651e77bac12f76d675d02ee2038164928b6caf54e4d5b78815681063` |
| GST | V4+ với GST, dự báo từ 0,4 s sau khi thấy người | model/stgcnn.onnx + model/gst.onnx | `365263639e4182da7f622fed3ee737c27c3dd17093db6ca3a9db506d93aeaced + 911fc2cacd5a95f5ca5f6babdaa527fbfc86e5e27a7dac34c25c51f2c2b6ac76` |

E2 và E3 dùng chung dự báo vì chỉ khác nhau trong bộ chấm điểm MPPI. Khác biệt của chúng chỉ có thể thấy ở phần vòng kín.

V4, V4+, NF và GST dùng bộ né V4, các cấu hình khác dùng bộ né V3. Trong 1,2 s đầu, V4 và V4+ lấy đúng đường của Full52 nên sai số ở đây bằng cấu hình Full52 có cùng dữ liệu vào (E0 và E3). NF cũng vậy. GST chỉ khác ở người mới thấy từ 0,4 đến 0,7 s, vì nó dự báo họ bằng mạng sớm hơn. Báo cáo không chấm dự báo từ 1,2 đến 4,8 s, far_horizon.py làm việc đó.

## Sai số trên tập chung

46029 cửa sổ có vị trí chuẩn, bộ hợp nhất thấy người trong 4618. Mọi cấu hình đều có dự báo trong 3562 cửa sổ, bảng này chỉ tính trên đó. Đơn vị cm.

|  | ADE | FDE 0,4 s | FDE 0,8 s | FDE 1,2 s | P90 FDE 1,2 s |
|---|---|---|---|---|---|
| M0 | 28,5 [24,0; 33,2] | 19,0 [16,6; 21,4] | 32,7 [27,2; 38,6] | 50,7 [41,8; 60,2] | 88,1 [74,3; 102,5] |
| V4+ | 25,4 [21,3; 29,7] | 16,7 [14,6; 18,8] | 29,5 [24,5; 34,8] | 45,6 [37,3; 54,4] | 79,8 [65,8; 91,5] |
| NF | 25,4 [21,3; 29,7] | 16,7 [14,6; 18,8] | 29,5 [24,5; 34,8] | 45,6 [37,3; 54,4] | 79,8 [65,8; 91,5] |
| GST | 25,3 [21,2; 29,6] | 16,7 [14,6; 18,8] | 29,4 [24,4; 34,6] | 45,3 [37,2; 53,9] | 79,0 [65,4; 91,5] |

### Chênh lệch theo cặp

Âm nghĩa là cấu hình đứng trước có sai số nhỏ hơn. Khoảng tin cậy chứa 0 thì chưa kết luận được. Tập chung không chứa người chưa đủ lịch sử, nên tác dụng của E2 chỉ hiện ở hai cột người mới.

|  | ADE (cm) | FDE 1,2 s (cm) | ADE người mới (cm) | FDE 1,2 s người mới (cm) |
|---|---|---|---|---|
| NF − V4+ | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] | 0,00 [0,00; 0,00] |
| GST − V4+ | -0,11 [-0,20; -0,03] | -0,32 [-0,54; -0,08] | 0,06 [-0,54; 0,95] | -0,27 [-1,53; 1,50] |
| GST − NF | -0,11 [-0,20; -0,03] | -0,32 [-0,54; -0,08] | 0,06 [-0,54; 0,95] | -0,27 [-1,53; 1,50] |
| GST − M0 | -3,14 [-3,85; -2,49] | -5,41 [-6,79; -4,22] | -0,87 [-1,75; 0,15] | -1,81 [-3,57; 0,26] |

### Theo chuyển động

Người mới tính trên tập đủ: cấu hình không có dự báo được chấm như người đứng yên. Các nhóm khác tính trên tập chung.

| ADE (cm) | Đi thẳng (2127 cửa sổ, 10 lượt) | Rẽ ≥ 45° (203 cửa sổ, 7 lượt) | Dừng (69 cửa sổ, 5 lượt) | Người mới (1263 cửa sổ, 10 lượt) |
|---|---|---|---|---|
| M0 | 21,7 [19,6; 24,8] | 80,0 [42,6; 152,9] | 45,7 [32,7; 69,5] | 44,6 [35,7; 56,6] |
| V4+ | 19,6 [17,6; 22,5] | 76,1 [40,8; 147,6] | 33,3 [23,2; 48,0] | 43,7 [35,1; 55,3] |
| NF | 19,6 [17,6; 22,5] | 76,1 [40,8; 147,6] | 33,3 [23,2; 48,0] | 43,7 [35,1; 55,3] |
| GST | 19,6 [17,5; 22,4] | 75,8 [40,9; 146,7] | 32,7 [23,2; 48,0] | 43,7 [35,1; 55,0] |

| FDE 1,2 s (cm) | Đi thẳng (2127 cửa sổ, 10 lượt) | Rẽ ≥ 45° (203 cửa sổ, 7 lượt) | Dừng (69 cửa sổ, 5 lượt) | Người mới (1263 cửa sổ, 10 lượt) |
|---|---|---|---|---|
| M0 | 35,9 [32,1; 41,0] | 163,1 [81,9; 319,2] | 88,2 [59,4; 144,2] | 80,1 [63,0; 101,4] |
| V4+ | 32,5 [28,9; 37,6] | 156,1 [78,7; 311,0] | 64,3 [43,3; 101,4] | 78,6 [62,2; 99,4] |
| NF | 32,5 [28,9; 37,6] | 156,1 [78,7; 311,0] | 64,3 [43,3; 101,4] | 78,6 [62,2; 99,4] |
| GST | 32,4 [28,7; 37,3] | 155,2 [78,4; 308,4] | 62,9 [41,5; 101,4] | 78,3 [62,1; 98,4] |

| P90 FDE 1,2 s (cm) | Đi thẳng (2127 cửa sổ, 10 lượt) | Rẽ ≥ 45° (203 cửa sổ, 7 lượt) | Dừng (69 cửa sổ, 5 lượt) | Người mới (1263 cửa sổ, 10 lượt) |
|---|---|---|---|---|
| M0 | 61,9 [54,0; 76,2] | 302,6 [130,7; 1143,7] | 156,7 [79,4; 309,3] | 182,6 [164,3; 200,0] |
| V4+ | 56,1 [50,8; 67,7] | 276,1 [129,1; 1143,7] | 127,3 [59,1; 227,3] | 182,2 [163,3; 198,5] |
| NF | 56,1 [50,8; 67,7] | 276,1 [129,1; 1143,7] | 127,3 [59,1; 227,3] | 182,2 [163,3; 198,5] |
| GST | 56,0 [51,3; 66,4] | 275,8 [129,1; 1124,9] | 127,3 [59,1; 227,3] | 182,8 [164,3; 198,6] |

## Không có dự báo

Trên 4618 cửa sổ bộ hợp nhất thấy người.

|  | Tổng (%) | Chưa đủ lịch sử, giữ đứng yên (%) | Không có người trong đầu ra (%) | Tin bị node từ chối |
|---|---|---|---|---|
| M0 | 22,9 [20,8; 25,1] | 6,0 [5,0; 7,3] | 16,9 [15,2; 18,6] | 343 |
| V4+ | 22,9 [20,8; 25,1] | 6,0 [5,0; 7,3] | 16,9 [15,2; 18,6] | 343 |
| NF | 22,9 [20,8; 25,1] | 6,0 [5,0; 7,3] | 16,9 [15,2; 18,6] | 343 |
| GST | 22,8 [20,8; 24,9] | 5,9 [5,0; 7,0] | 16,9 [15,2; 18,6] | 343 |

## Theo dõi và độ ổn định

|  | Đổi ID mỗi lượt | Chờ dự báo đầu tiên (s) | Không kịp có dự báo (%) | Chờ đủ lịch sử (s) | Không kịp đủ lịch sử (%) | Độ nhảy (cm) | Độ nhảy P95 (cm) | Khung bị rớt (%) |
|---|---|---|---|---|---|---|---|---|
| M0 | 0,12 [0,05; 0,20] | 0,17 [0,13; 0,23] | 3,1 [0,7; 6,5] | 0,71 [0,68; 0,76] | 11,6 [5,8; 17,9] | 6,4 [5,8; 7,0] | 16,7 [14,8; 19,2] | 3,73 [2,40; 5,11] |
| V4+ | 0,12 [0,05; 0,20] | 0,17 [0,13; 0,23] | 3,1 [0,7; 6,5] | 0,71 [0,68; 0,76] | 11,6 [5,8; 17,9] | 8,0 [7,5; 8,5] | 20,6 [19,1; 22,6] | 3,73 [2,40; 5,11] |
| NF | 0,12 [0,05; 0,20] | 0,17 [0,13; 0,23] | 3,1 [0,7; 6,5] | 0,71 [0,68; 0,76] | 11,6 [5,8; 17,9] | 8,0 [7,5; 8,5] | 20,6 [19,1; 22,6] | 3,73 [2,40; 5,11] |
| GST | 0,12 [0,05; 0,20] | 0,17 [0,12; 0,22] | 3,1 [0,7; 6,5] | 0,39 [0,37; 0,45] | 8,5 [4,1; 12,9] | 8,0 [7,5; 8,5] | 21,0 [19,9; 22,6] | 3,73 [2,40; 5,11] |

## Với lịch sử từ vị trí chuẩn

Tách lỗi của cảm biến, bộ theo dõi và bộ hợp nhất khỏi lỗi của model. Cùng 3181 cửa sổ cho mọi ô. Cột giảm dương nghĩa là lịch sử chuẩn cho sai số nhỏ hơn.

| FDE 1,2 s | Tất cả: hợp nhất (cm) | Tất cả: chuẩn (cm) | Tất cả: giảm (%) | Đi thẳng: hợp nhất (cm) | Đi thẳng: chuẩn (cm) | Đi thẳng: giảm (%) | Rẽ ≥ 45°: hợp nhất (cm) | Rẽ ≥ 45°: chuẩn (cm) | Rẽ ≥ 45°: giảm (%) |
|---|---|---|---|---|---|---|---|---|---|
| GST | 45,2 [37,3; 53,3] | 35,4 [28,9; 42,2] | 21,6 [18,3; 25,0] | 31,9 [28,8; 36,0] | 24,3 [21,1; 27,7] | 24,1 [19,4; 29,8] | 146,6 [80,4; 281,5] | 127,7 [59,6; 261,0] | 12,9 [4,8; 26,3] |

## Thời gian và bộ nhớ

> Đo trên máy này, **không phải Jetson**. Chỉ dùng để so sánh thô giữa các model.

|  | Suy luận P50 (ms) | Suy luận P95 (ms) | Node P50 (ms) | Node P95 (ms) | Tuổi lưới P50 (ms) | Tuổi lưới P95 (ms) | RAM cao nhất (MiB) | Nạp model (MiB) |
|---|---|---|---|---|---|---|---|---|
| M0 | 0,02 | 0,03 | 0,05 | 1,15 | 131 | 148 | 121 | 18 |
| V4+ | 0,54 | 1,03 | 0,07 | 4,78 | 132 | 149 | 150 | 40 |
| NF | 0,54 | 1,08 | 0,08 | 4,91 | 132 | 149 | 150 | 40 |
| GST | 1,55 | 2,87 | 0,07 | 5,97 | 132 | 150 | 157 | 47 |

## Vòng kín

153 cảnh mỗi cấu hình, 91 cảnh có xung đột thật, 55 cảnh không có. Kiểu lái `mecanum`. Khi không có ai, robot ảo có độ giật 27,2 m/s³ và đi 2,64 m trong 6 s.

|  | Va chạm (% số cảnh) | Khoảng hở nhỏ nhất (cm) | P10 khoảng hở (cm) | Bỏ sót xung đột (%) | Phản ứng sớm (s) | Nhường nhầm (%) | Độ giật (m/s³) | Số lần dừng mỗi cảnh | Quãng đường 6 s (m) |
|---|---|---|---|---|---|---|---|---|---|
| M0 | 40,5 [32,0; 50,0] | -8,0 [-12,4; -3,3] | -30,0 [-30,0; -30,0] | 54,9 [42,1; 67,4] | 0,51 [0,39; 0,66] | 9,1 [0,0; 20,8] | 27,1 [26,5; 27,6] | 0,12 [0,06; 0,20] | 2,53 [2,48; 2,57] |
| V4+ | 42,5 [33,1; 53,0] | -9,5 [-13,1; -5,8] | -30,0 [-30,0; -30,0] | 50,5 [37,9; 62,7] | 0,66 [0,50; 0,84] | 10,9 [0,0; 23,1] | 27,1 [26,5; 27,7] | 0,03 [0,00; 0,08] | 2,58 [2,54; 2,62] |
| NF | 41,8 [33,1; 51,7] | -9,5 [-13,1; -6,0] | -30,0 [-30,0; -30,0] | 48,4 [35,5; 61,3] | 0,69 [0,51; 0,86] | 10,9 [0,0; 23,1] | 27,3 [26,4; 28,4] | 0,02 [0,00; 0,04] | 2,58 [2,53; 2,62] |
| GST | 43,1 [34,8; 52,3] | -8,9 [-12,6; -5,1] | -30,0 [-30,0; -30,0] | 47,3 [35,0; 59,6] | 0,91 [0,74; 1,14] | 14,5 [4,8; 27,3] | 27,5 [26,8; 28,2] | 0,06 [0,01; 0,12] | 2,56 [2,51; 2,61] |

## Độ bền

Nhiễu cộng vào vị trí của `/perception/tracked_objects` và `/perception/human_detections`, mất khung bỏ cả tin của từng cảm biến. Sau đó chạy lại đúng `SensorFusion` của robot. Seed 0. Mỗi dòng dùng tập chung của các cấu hình trong bảng ở điều kiện đó.

| ADE (cm) | Cửa sổ chung | V4+ | NF | GST |
|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 3562 | 25,4 [21,3; 29,7] | 25,4 [21,3; 29,7] | 25,3 [21,2; 29,6] |
| nhiễu 0 cm, mất 10% | 3491 | 25,7 [21,6; 29,8] | 25,7 [21,6; 29,8] | 25,5 [21,6; 29,7] |
| nhiễu 0 cm, mất 30% | 3285 | 26,4 [22,5; 30,3] | 26,4 [22,5; 30,3] | 26,3 [22,5; 30,1] |
| nhiễu 5 cm, mất 0% | 3518 | 28,0 [24,3; 31,8] | 28,0 [24,3; 31,8] | 28,0 [24,3; 31,9] |
| nhiễu 5 cm, mất 10% | 3480 | 28,6 [24,8; 32,6] | 28,6 [24,8; 32,6] | 28,5 [24,7; 32,5] |
| nhiễu 5 cm, mất 30% | 3274 | 30,4 [26,6; 34,1] | 30,4 [26,6; 34,1] | 30,2 [26,4; 33,8] |
| nhiễu 10 cm, mất 0% | 3416 | 35,0 [31,7; 38,8] | 35,0 [31,7; 38,8] | 35,0 [32,0; 38,8] |
| nhiễu 10 cm, mất 10% | 3375 | 35,8 [32,9; 38,9] | 35,8 [32,9; 38,9] | 35,7 [32,7; 38,8] |
| nhiễu 10 cm, mất 30% | 3151 | 38,6 [35,4; 42,2] | 38,6 [35,4; 42,2] | 38,5 [35,6; 41,9] |

| FDE 1,2 s (cm) | Cửa sổ chung | V4+ | NF | GST |
|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 3562 | 45,6 [37,3; 54,4] | 45,6 [37,3; 54,4] | 45,3 [37,2; 53,9] |
| nhiễu 0 cm, mất 10% | 3491 | 45,8 [37,8; 54,2] | 45,8 [37,8; 54,2] | 45,5 [37,5; 53,7] |
| nhiễu 0 cm, mất 30% | 3285 | 46,8 [39,0; 54,7] | 46,8 [39,0; 54,7] | 46,4 [38,8; 54,1] |
| nhiễu 5 cm, mất 0% | 3518 | 48,9 [41,0; 56,7] | 48,9 [41,0; 56,7] | 48,7 [41,0; 56,5] |
| nhiễu 5 cm, mất 10% | 3480 | 49,6 [41,8; 57,5] | 49,6 [41,8; 57,5] | 49,3 [41,6; 57,2] |
| nhiễu 5 cm, mất 30% | 3274 | 52,0 [44,5; 59,6] | 52,0 [44,5; 59,6] | 51,5 [44,0; 59,0] |
| nhiễu 10 cm, mất 0% | 3416 | 58,5 [51,6; 66,5] | 58,5 [51,6; 66,5] | 58,5 [52,0; 66,1] |
| nhiễu 10 cm, mất 10% | 3375 | 59,5 [53,2; 66,0] | 59,5 [53,2; 66,0] | 59,2 [52,9; 65,8] |
| nhiễu 10 cm, mất 30% | 3151 | 63,4 [56,7; 70,7] | 63,4 [56,7; 70,7] | 63,1 [57,0; 70,1] |

| Không có dự báo (%) | Cửa sổ chung | V4+ | NF | GST |
|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 3562 | 22,9 [20,8; 25,1] | 22,9 [20,8; 25,1] | 22,8 [20,8; 24,9] |
| nhiễu 0 cm, mất 10% | 3491 | 24,4 [21,8; 27,0] | 24,4 [21,8; 27,0] | 24,3 [21,7; 26,7] |
| nhiễu 0 cm, mất 30% | 3285 | 28,9 [25,7; 31,3] | 28,9 [25,7; 31,3] | 28,3 [25,3; 30,8] |
| nhiễu 5 cm, mất 0% | 3518 | 23,8 [21,6; 26,1] | 23,8 [21,6; 26,1] | 23,7 [21,6; 26,0] |
| nhiễu 5 cm, mất 10% | 3480 | 24,6 [22,4; 26,8] | 24,6 [22,4; 26,8] | 24,5 [22,3; 26,6] |
| nhiễu 5 cm, mất 30% | 3274 | 29,1 [25,7; 31,9] | 29,1 [25,7; 31,9] | 28,5 [25,4; 31,2] |
| nhiễu 10 cm, mất 0% | 3416 | 26,0 [23,2; 29,2] | 26,0 [23,2; 29,2] | 26,0 [23,2; 29,1] |
| nhiễu 10 cm, mất 10% | 3375 | 26,9 [23,8; 30,5] | 26,9 [23,8; 30,5] | 26,7 [23,7; 30,1] |
| nhiễu 10 cm, mất 30% | 3151 | 31,8 [29,5; 34,5] | 31,8 [29,5; 34,5] | 31,2 [29,0; 33,8] |

| Đổi ID mỗi lượt | Cửa sổ chung | V4+ | NF | GST |
|---|---|---|---|---|
| nhiễu 0 cm, mất 0% | 3562 | 0,12 [0,05; 0,20] | 0,12 [0,05; 0,20] | 0,12 [0,05; 0,20] |
| nhiễu 0 cm, mất 10% | 3491 | 0,07 [0,00; 0,15] | 0,07 [0,00; 0,15] | 0,07 [0,00; 0,15] |
| nhiễu 0 cm, mất 30% | 3285 | 0,07 [0,00; 0,15] | 0,07 [0,00; 0,15] | 0,07 [0,00; 0,15] |
| nhiễu 5 cm, mất 0% | 3518 | 0,17 [0,05; 0,30] | 0,17 [0,05; 0,30] | 0,17 [0,05; 0,30] |
| nhiễu 5 cm, mất 10% | 3480 | 0,15 [0,05; 0,25] | 0,15 [0,05; 0,25] | 0,15 [0,05; 0,25] |
| nhiễu 5 cm, mất 30% | 3274 | 0,23 [0,05; 0,42] | 0,23 [0,05; 0,42] | 0,23 [0,05; 0,42] |
| nhiễu 10 cm, mất 0% | 3416 | 0,50 [0,30; 0,72] | 0,50 [0,30; 0,72] | 0,50 [0,30; 0,72] |
| nhiễu 10 cm, mất 10% | 3375 | 0,47 [0,23; 0,75] | 0,47 [0,23; 0,75] | 0,47 [0,23; 0,75] |
| nhiễu 10 cm, mất 30% | 3151 | 0,53 [0,23; 0,82] | 0,53 [0,23; 0,82] | 0,53 [0,23; 0,82] |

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
