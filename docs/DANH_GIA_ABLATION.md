# Đánh giá ablation offline

Một lệnh đọc các bag đã chốt trong manifest, chạy lại node dự báo và bộ lập kế hoạch thật, rồi ghi toàn bộ bảng so sánh.
Công cụ không chạy node nào của robot và không gửi lệnh nào. Cách thu dữ liệu nằm ở [THU_DU_LIEU.md](THU_DU_LIEU.md).

## Các cấu hình

| | Nội dung | Tham số |
|---|---|---|
| E0 | Full52, node gốc của commit `1678a65` | chạy đúng file script của commit đó |
| E1 | E0 + ID và thời điểm đo thật | `social_fused_ids:=true social_warm_start:=false` |
| E2 | E1 + vận tốc cho người mới | thêm `social_warm_start:=true` |
| E3 | E2 + giảm ảnh hưởng đường thẳng | thêm `model_veto: true` trong bộ chấm điểm MPPI |
| M0 | E3 với CV8 (mức sàn) | `social_profile:=cv8` |
| M1 | E3 với TUTR | `social_profile:=tutr` |
| M2 | E3 với IMM | `social_profile:=imm` |
| V4 | Profile `dual`, node gốc của commit `9a2e09c` | chạy đúng file script của commit đó |
| V4+ | V4 + ID, thời điểm đo thật và người mới | `social_profile:=dual social_fused_ids:=true social_warm_start:=true` |

E0 đến M2 dùng bộ né V3. V4 và V4+ dùng bộ né V4. Mọi cấu hình dùng chung tham số Nav2, MPPI và `social_weight` trong repo.

E3 chỉ khác E2 ở bộ chấm điểm MPPI. Hai cấu hình vì vậy có cùng dự báo, cùng ADE và FDE; khác biệt chỉ có thể hiện ở phần vòng kín.

`dual` lấy đúng đường của Full52 trong 1,2 s đầu, và công cụ chỉ chấm sai số tới 1,2 s. Vì vậy V4 có cùng ADE và FDE với E0,
V4+ có cùng ADE và FDE với E3. Muốn biết phần dự báo xa và bộ né V4 có ích không thì xem phần vòng kín.

## Chạy

Cần ROS 2 Jazzy, Nav2 và ONNX Runtime. Trên robot, `bash setup_social.sh` đã cài đủ, công cụ tự dùng môi trường Python đó.
Lần đầu công cụ biên dịch bản riêng trong `~/.cache/dynamuhsim_ablation`, không đụng tới workspace của robot.
Trên Jetson bước này biên dịch từng file một để không hết RAM, nên lâu hơn nhiều so với PC.

Thử công cụ khi chưa có bag:

```bash
python3 ros2/mecanum_social_grid/tools/ablation/ablation.py --synthetic
```

Chấm tập validation, dùng trong lúc phát triển:

```bash
python3 ros2/mecanum_social_grid/tools/ablation/ablation.py --manifest ~/dynamuhsim_data/manifests/v1.json
```

Chấm tập test, **một lần**, sau khi đã chọn xong model và mọi tham số:

```bash
python3 ros2/mecanum_social_grid/tools/ablation/ablation.py --manifest ~/dynamuhsim_data/manifests/v1.json --final
```

Không có `--final` thì công cụ không mở bag nào của tập test. Báo cáo của tập test ghi rõ trước đó đã chấm bao nhiêu lần
trong cùng thư mục kết quả.

| Tùy chọn | Mặc định | Ý nghĩa |
|---|---|---|
| `--backend tensorrt` | `cpu` | Dùng TensorRT, chỉ có trên Jetson |
| `--drive diff_drive` | `mecanum` | Kiểu lái của robot ảo |
| `--seed` | 0 | Seed của nhiễu, mất khung và bootstrap |
| `--scene-every` | 2 | Cứ bao nhiêu giây trong bag thì bắt đầu một cảnh vòng kín |
| `--scene-seeds` | 1 | Số lần lặp mỗi cảnh với seed MPPI khác nhau |
| `--grid-delay-ms` | 20 | Trễ từ lúc node phát lưới đến lúc MPPI nhận. Đây là giả định, chưa đo trên robot |
| `--workers` | số nhân − 2, tối đa 8 | Số tiến trình chạy song song |
| `--output` | `<dữ liệu>/ablation/<manifest>_<tập>_<giờ>` | Phải là thư mục chưa có, công cụ không ghi đè |

Muốn lấy số độ trễ và RAM cho báo cáo thì chạy trên Jetson, lúc robot không chạy gì khác. Phần này luôn đo riêng từng cấu hình.

## Kết quả

| File | Nội dung |
|---|---|
| `report.md` | Báo cáo tiếng Việt, kèm định nghĩa của mọi thông số |
| `results.json` | Mọi số liệu, commit, file đã sửa so với commit, cấu hình, SHA-256 của model và manifest |
| `metrics.csv` | Mỗi dòng một số: cấu hình, điều kiện, nhóm, giá trị, khoảng tin cậy, số cửa sổ, số lượt |
| `scenes.csv` | Từng cảnh vòng kín |

Kết quả từ dữ liệu tổng hợp có tiêu đề `DỮ LIỆU TỔNG HỢP` trong báo cáo, `TONG_HOP` ở mọi dòng CSV và `"synthetic": true` trong JSON.
**Không dùng chúng để chọn model.**

## Cách chấm

Bag được đọc lại từ đầu vào thô `/perception/tracked_objects` và `/perception/human_detections`. Mỗi lượt đi qua các bước sau:

1. **Bộ hợp nhất.** Cấu hình thường dùng `/perception/fused_objects` đã ghi. Phần độ bền thêm nhiễu và bỏ khung ở đầu vào thô,
   rồi chạy lại đúng mã C++ `SensorFusion`.
2. **Node dự báo.** Chạy node thật với đồng hồ lấy từ bag. E0 dùng script của `1678a65`, V4 dùng script của `9a2e09c`.
3. **Cùng cửa sổ.** Cửa sổ được chọn từ bag và vị trí chuẩn, không phụ thuộc model. Bảng chính chỉ gồm cửa sổ mà mọi cấu hình
   đều có dự báo. Số cửa sổ không có dự báo được báo riêng.
4. **Vòng kín.** MPPI và `SocialGridCritic` thật lái một robot ảo trong thời gian mô phỏng, qua cảnh có người đi đúng quỹ đạo chuẩn.
5. **Khoảng tin cậy.** Bootstrap 2000 lần, mỗi lần lấy lại cả lượt chạy.

Khi so hai cấu hình, đọc bảng **Chênh lệch theo cặp**. Nếu khoảng tin cậy chứa 0 thì dữ liệu chưa đủ để kết luận.
Với ít lượt (dưới khoảng 10), khoảng bootstrap thường hẹp hơn thực tế.

## Giới hạn

- Người trong bag không phản ứng với robot ảo. Vòng kín chỉ cho thấy bộ lập kế hoạch dùng dự báo ra sao.
- Vòng kín không có tường và vật cản tĩnh, không có `velocity_smoother`, và giả định robot theo lệnh tuyệt đối.
- Nhiễu cộng vào đầu ra của bộ theo dõi LiDAR và bộ phát hiện người, không phải vào tia quét hay ảnh.
- Chỉ dùng các lượt robot đứng yên và đã có `reference.csv`. Các lượt bị bỏ được liệt kê kèm lý do.
- Bộ hợp nhất thật nhận tin từ hai cảm biến theo thứ tự có thể đổi giữa các lần chạy, nên bản chạy lại không trùng tuyệt đối
  bản ghi. Mục *Độ bền* của báo cáo cho biết độ lệch này trên chính dữ liệu của bạn.

## Kiểm tra công cụ

```bash
python3 ros2/mecanum_social_grid/test/check_ablation.py
```

Các lớp test: `MetricTests` và `ManifestTests` không cần ROS; `ReplayTests` so E0 và V4 với các công tắc của nhánh này và so bộ hợp nhất
chạy lại với bản ghi; `PipelineTests` chạy cả lệnh trên dữ liệu tổng hợp.
