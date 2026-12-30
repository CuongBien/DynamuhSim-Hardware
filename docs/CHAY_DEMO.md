# Chạy demo: ba phương pháp, ba thư mục

Mỗi phương pháp có thư mục, nhánh và workspace riêng. Các nhánh chỉ khác nhau **một chữ** trong
`ros2/dynamuhsim_navigation/config/social_profile.txt`, nên sửa lỗi chung ở một nhánh rồi gộp sang nhánh khác không đụng nhau.

| Phương pháp | Thư mục robot | Thư mục web | Nhánh (cả hai repo) | Workspace |
|---|---|---|---|---|
| **`jmid`, nên dùng cho demo** | `~/DynamuhSim-Hardware-demo-jmid` | `~/DynamuhSim-Website-demo-jmid` | `feat/demo-jmid` | `~/dynamuhsim_demo_jmid_ws` |
| `near_far`, dự phòng | `~/DynamuhSim-Hardware-demo-near-far` | `~/DynamuhSim-Website-demo-near-far` | `feat/demo-near-far` | `~/dynamuhsim_demo_near_far_ws` |
| `jmid_risk`, hơn ở góc khuất | `~/DynamuhSim-Hardware-jmid-risk` | `~/DynamuhSim-Website-jmid-risk` | `feat/jmid-risk-mppi` | `~/dynamuhsim_jmid_risk_ws` |

## Lệnh

Chạy trong thư mục robot của phương pháp đã chọn. Mỗi lúc chỉ chạy một phương pháp.

```bash
cd ~/DynamuhSim-Hardware-demo-jmid
bash v4.sh check                 # cổng, camera, model
bash v4.sh demo e2_tang1_01      # motor TẮT, xem dự đoán trên RViz. Chạy cái này trước
bash v4.sh web e2_tang1_01       # cửa sổ 1: Nav2 và AI, chờ web. BẬT MOTOR khi web giành quyền lái
bash v4.sh bridge control        # cửa sổ 2: tự lấy đúng thư mục web cùng tên
bash v4.sh ai                    # xem đang chạy bản nào. Dòng đầu phải ghi profile=jmid
```

Gộp sửa lỗi chung sang nhánh khác: `git merge feat/jmid-risk-mppi`. Tệp `social_profile.txt` giữ nguyên của từng nhánh.

## Robot thấy gì

| Vùng | Cảm biến | Ghi chú |
|---|---|---|
| Người trong góc nhìn camera | YOLO và ảnh độ sâu | Trong góc nhìn, camera quyết định ai là người |
| Người đi lại ngoài góc nhìn | LiDAR (`social_lidar_movers`) | Tự bật với cả ba bản. Người đứng yên vẫn là vật cản, không có dự báo |
| Người vừa đi khuất | Nhớ 2,5 s (`social_memory`) | |
| Vật cao dưới 24 cm và mép sàn | Ảnh độ sâu (`use_depth_costmap`, `use_traversability_costmap`) | LiDAR quét ở 24 cm nên bỏ qua. Giờ bật cả khi chạy bằng web |

Camera thấy sàn từ 0,42 m phía trước, chỉ ở phía trước. Vật thấp ở bên hông, phía sau hoặc sát hơn 0,42 m mà trước đó chưa thấy thì robot không biết.

## Lỗi đã sửa (30/12/2026)

- **Rơi ảnh.** Bộ nhớ chung mặc định của Fast DDS là 512 KB, nhỏ hơn một ảnh màu 921 KB. Thêm luồng độ sâu thì một phần ba đến một nửa
  số ảnh YOLO cần bị mất hoặc tới trễ. Camera giờ dùng 16 MB (`camera_dds.xml`).
- **Lọc sàn bỏ một nửa số ảnh.** Giới hạn 10 Hz với camera 15 Hz thành 7,5 Hz. Giờ dùng mọi ảnh.
- **Chế độ web không dùng ảnh độ sâu** cho vật thấp.
- **Mất cảm biến thì robot chạy tiếp gần 1 s.** Giới hạn giờ là 0,5 s thay cho 1,0 s.
- **Camera, LiDAR hoặc YOLO chết thì không tự bật lại.** Giờ tự bật sau 2 s, robot dừng trong lúc đó.
- **`jmid` không tự bật người do LiDAR thấy.**

## Đã đo

Camera và LiDAR thật, robot đứng yên, đủ Nav2 và AI, không nối ESP32:

| | Trước | Sau, `jmid` | Sau, `near_far` | Sau, `jmid_risk` |
|---|---|---|---|---|
| YOLO | 6,7 đến 10,3 Hz | gần 15 Hz | gần 15 Hz | gần 15 Hz |
| Khoảng trống lớn nhất của YOLO | 676 đến 734 ms | 133 ms | 133 ms | 133 ms |
| Ảnh màu không tới YOLO | 54 / 176 đến 99 / 188 | 4 / 838 | 3 / 656 | 7 / 633 |
| Ảnh độ sâu thiếu ngay từ camera | | 4 / 838 | 3 / 666 | 7 / 675 |
| Muốn đi mà bị dừng oan | | 0 / 1140 lệnh | 0 / 857 | 0 / 774 |

Số ảnh YOLO còn thiếu bằng đúng số ảnh độ sâu thiếu từ camera. Số thứ tự do camera ghi cho thấy ảnh mất trước khi tới phần mềm,
kể cả khi chỉ chạy camera. Cáp hoặc cổng USB là chỗ nên thử thay. Mỗi lần như vậy robot chờ thêm 67 ms.

Tắt đột ngột chương trình camera khi Nav2 đang ra lệnh đi: robot nhận lệnh dừng sau 0,35 đến 0,37 s (giới hạn cũ: 0,85 s), và nhận lại
lệnh đi sau khi camera tự bật lại, 4 đến 6 s kể từ lúc mất. LiDAR, đo với giới hạn cũ: dừng sau 0,83 s, đi lại lúc 5,4 s.

Lái mô phỏng, cảm biến giả, phần mềm thật của chế độ web, đích cách 4 m, hộp cao 10 cm:

| | Hộp giữa đường | Hành lang 1,2 m, còn lối 65 cm | Hộp chắn kín lối |
|---|---|---|---|
| Chế độ web cũ, chỉ LiDAR (`jmid`) | **đâm** | chưa thử | chưa thử |
| `jmid` | tới, cách hộp 14, 4, 12 cm | tới, cách 15 cm | không đâm, cách 12 cm |
| `near_far` | tới, cách 9 cm | tới, cách 15 cm | không đâm, cách 13 cm |
| `jmid_risk` | tới, cách 12 cm | tới, cách 14 cm | không đâm, cách 11 cm |

Trừ `jmid` với hộp giữa đường (3 lượt), mỗi ô là một lượt, trong cảnh không có người. Các số này cho thấy phần vật thấp hoạt động, không dùng để
xếp hạng ba bản. Xếp hạng với người: [bảng so sánh](SO_DO_DUAL_NEAR_FAR.md#7-bản-nào-tốt-nhất-theo-số-liệu).

**Chưa làm:** chưa bật motor trên robot thật với cấu hình này, chưa thử với người thật. `v4.sh nav` còn thêm bộ giám sát mặt sàn chặt hơn,
có thể đứng lại khi chưa thấy sàn; phép thử lái ở trên không gồm chế độ đó.
