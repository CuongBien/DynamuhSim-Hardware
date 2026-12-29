# Tổng kết: thử GST trên Jetson Orin Nano Super

Đo ngày 29/12/2026 trên nhánh `feat/social-gst`, commit `d01a945`, không sửa mã. Motor tắt trong mọi phép thử.
MAXN_SUPER, L4T R39.2.2, TensorRT 11.4.1.31. Cách hoạt động và kết quả trên dữ liệu công khai: [SOCIAL_GST.md](SOCIAL_GST.md).

## 1. Bảng tổng kết

| Hạng mục | Kết quả | Đánh giá |
|---|---|---|
| Chuyển GST sang TensorRT | Lệch CPU tối đa 0,0000004 m | Đạt |
| Tốc độ một khung, 12 người | 64,3 ms trên CPU, 15,0 ms trên GPU | Đạt, nhanh hơn 4,3 lần |
| Chạy thời gian thực (cảm biến giả lập) | 15 lưới/giây, tuổi lưới p95 128 ms | Đạt |
| Chạy liên tục 10 phút (cảm biến giả lập) | 9.000 lưới, 0 lưới lỗi, bộ nhớ không tăng, cao nhất 47,8 °C | Đạt |
| Bộ test của nhánh | 30 PASS, 0 FAIL, 0 SKIP | Đạt |
| Né người so với V4 (mô phỏng, 7 seed) | Xa hơn 4 đến 10 cm ở 5/6 cảnh, gần hơn 3 cm ở 1 cảnh | Hơi tốt hơn, mẫu nhỏ |
| Camera, LiDAR, ESP32 thật cùng Nav2 | Chạy thông, 0 lưới lỗi, 0 lệnh vận tốc tới ESP32 | Đạt |
| Tần số YOLO khi chạy cùng Nav2 | 7,0 đến 7,5 Hz, cần 15 Hz | **Chưa đạt**, V4 cũng vậy |
| Dự báo người trên camera trực tiếp | Không có ai trước camera | **Chưa đánh giá** |
| Robot tự lái, có người thật | Chưa thử | **Chưa đánh giá** |

**Kết luận:** GST chạy tốt trên GPU của Jetson. Chưa nên lái thật cho tới khi xử lý xong mục 6.

## 2. Tốc độ: CPU so với TensorRT

Trọn một khung: các mạng, ghép dự báo và vẽ 13 lưới chi phí. 120 lần đo, p50 / p95, ms.

| Model | Số người | CPU | TensorRT | Nhanh hơn (p50) |
|---|---:|---:|---:|---:|
| **GST** | 1 | 11,2 / 11,4 | 7,8 / 8,0 | 1,4 lần |
| **GST** | 4 | 28,3 / 28,6 | 11,0 / 11,2 | 2,6 lần |
| **GST** | 12 | 64,3 / 65,6 | 15,0 / 18,1 | 4,3 lần |
| V4 (`dual`) | 1 | 6,4 / 6,5 | 2,7 / 2,9 | 2,4 lần |
| V4 (`dual`) | 4 | 19,6 / 20,0 | 4,2 / 4,5 | 4,6 lần |
| V4 (`dual`) | 12 | 57,0 / 58,1 | 8,1 / 8,5 | 7,0 lần |

- GST nặng hơn V4 nhưng còn xa giới hạn 67 ms của một khung 15 Hz.
- Riêng mạng GST với 1 người, GPU không nhanh hơn CPU (đều khoảng 1,9 ms). Phần lợi chính là vẽ lưới trên GPU.
- Engine dùng FP32. Chưa thử FP16.

## 3. Bộ test

| Nhóm | Đạt |
|---|---:|
| Môi trường, launch và điều hướng | 7/7 |
| Dự báo trên CPU và GPU | 6/6 |
| So với các nhánh cũ | 3/3 |
| Nhường nhầm, với MPPI thật | 6/6 |
| Vòng kín | 1/1 |
| Thời gian thực, gồm bag camera thật | 6/6 |
| Chạy liên tục 10 phút | 1/1 |
| **Tổng** | **30/30** |

Với bag hành lang trường (12 giây), YOLO tìm thấy 213 khung người, 153 khung có vị trí trong odom, và GST ra 106 lượt dự báo người đang đi.
Bag không có vị trí đúng nên không chấm được sai số.

## 4. Né người trong mô phỏng

6 cảnh, seed 21 đến 27. Khoảng cách từ tâm đến tâm, trung bình, mét. "Đúng bên" là robot lệch hơn 5 cm về phía đối diện người.

| Cảnh | V4 | GST | Chênh | Đúng bên V4 | Đúng bên GST |
|---|---:|---:|---:|---:|---:|
| Đứng đối diện, bước sang trái | 0,91 | 0,97 | +0,06 | 7/7 | 7/7 |
| Đứng đối diện, bước sang phải | 0,90 | 0,96 | +0,06 | 7/7 | 7/7 |
| Đi tới, né sang trái | 0,87 | 0,97 | +0,10 | 7/7 | 7/7 |
| Đi tới, né sang phải | 0,72 | 0,69 | **-0,03** | 5/7 | 5/7 |
| Đi thẳng vào robot | 0,59 | 0,63 | +0,04 | - | - |
| Cắt ngang | 0,84 | 0,89 | +0,05 | 3/7 | 6/7 |

Seed 21 dự báo trên CPU, seed 22 đến 27 trên TensorRT.
Trên 153 cảnh dựng từ quỹ đạo người thật, [SOCIAL_GST.md](SOCIAL_GST.md) báo tỉ lệ va chạm **bằng nhau, 34,6 %**. Lần này không chạy lại phép đo đó,
nên chưa thể nói GST an toàn hơn V4.

## 5. Phần cứng thật, motor tắt

Camera D435i, RPLIDAR C1, ESP32 và Nav2 cùng chạy. GST đo 40 giây, V4 đo 25 giây.

| Số đo | GST | V4 | Mong đợi |
|---|---:|---:|---:|
| IMU (Hz) | 100,1 | 100,1 | 100 |
| Encoder (Hz) | 20 | 20 | 20 |
| LiDAR (Hz) | 10 | 10 | 10 |
| EKF (Hz) | 50 | 50 | 50 |
| Camera màu (Hz) | 13,9 | 14,0 | 15 |
| **YOLO (Hz)** | **7,5** | **7,0** | **15** |
| Khoảng trống YOLO dài nhất (ms) | 755 | 789 | - |
| Tuổi lưới p95 (ms) | 152 | 148 | dưới 400 |
| RAM của node dự báo (MiB) | 840 | 696 | - |
| Lệnh vận tốc tới ESP32 | 0 | 0 | 0 |

## 6. Việc còn lại

| # | Việc | Hiện trạng |
|---|---|---|
| 1 | Đưa YOLO về gần 15 Hz khi chạy cùng Nav2 | Không có Nav2 thì đạt 14,9 Hz. Chưa rõ nguyên nhân. CPU trung bình 58 % mỗi nhân, có lúc 100 %. Ảnh hưởng tới dự báo chưa đo |
| 2 | Chạy camera trực tiếp có người đi ngang | Hai lượt demo đều thấy 0 người |
| 3 | Cải thiện cảnh người đi tới rồi né sang phải | GST trung bình 0,69 m, đúng bên 5/7 |
| 4 | Chạy ESP32 ở ROS domain 0 | Đặt `XRCE_DOMAIN_ID_OVERRIDE=78` thì topic vẫn nằm ở domain 0 |
| 5 | Lái thật ở tốc độ thấp | Chỉ làm sau việc 1 và 2, có người giữ nút dừng |

## 7. Chạy lại

```bash
bash setup_social.sh                                       # build engine và workspace
bash run_jetson_tests.sh                                   # toàn bộ test, motor không chạy
bash start_social_demo.sh social_mode:=mppi social_source:=fused rviz:=false   # phần cứng thật, motor tắt
```
