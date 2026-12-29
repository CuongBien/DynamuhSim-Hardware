# Đánh giá ablation offline

Một lệnh đọc các bag đã chốt trong manifest, chạy lại node dự báo và bộ lập kế hoạch thật, rồi ghi toàn bộ bảng so sánh.
Công cụ không gửi lệnh nào tới robot. Muốn dùng bag tự ghi thay cho bộ công khai thì xem [THU_DU_LIEU.md](THU_DU_LIEU.md).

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
| M3 | E3 với Full52 train lại | `social_profile:=full52_robust` |
| M4 | E3 với TUTR train lại | `social_profile:=tutr_robust` |
| V4 | Profile `dual`, node gốc của commit `9a2e09c` | chạy đúng file script của commit đó |
| V4+ | V4 + ID, thời điểm đo thật và người mới | `social_profile:=dual social_fused_ids:=true social_warm_start:=true` |
| NF | V4+ với mạng xa của [GAN_XA](GAN_XA.md) và ngưỡng gần, xa của bộ né | `social_profile:=near_far`, còn lại như V4+ |
| GST | V4+ với [GST](SOCIAL_GST.md) | `social_profile:=gst`, còn lại như V4+ |

E0 đến M4 dùng bộ né V3. V4, V4+, NF và GST dùng bộ né V4. Thêm `--only M0,V4+,GST` để chỉ chấm vài cấu hình. Mọi cấu hình dùng chung tham số Nav2, MPPI và `social_weight` trong repo.

E3 chỉ khác E2 ở bộ chấm điểm MPPI. Hai cấu hình vì vậy có cùng dự báo, cùng ADE và FDE; khác biệt chỉ có thể hiện ở phần vòng kín.

`dual` lấy đúng đường của Full52 trong 1,2 s đầu, và công cụ chỉ chấm sai số tới 1,2 s. Vì vậy V4 có cùng ADE và FDE với E0,
V4+ có cùng ADE và FDE với E3. Muốn biết phần dự báo xa và bộ né V4 có ích không thì xem phần vòng kín.

## Dữ liệu: THÖR-MAGNI

So sánh model dùng bộ dữ liệu công khai [THÖR-MAGNI v2.0](https://zenodo.org/records/13865754) (CC BY 4.0), không cần tự thu.
Hai lệnh tải 52 file quỹ đạo, khoảng 1 GB, rồi tạo lượt chạy và manifest cho một ngày ghi:

```bash
python3 ros2/mecanum_social_grid/tools/ablation/thor_magni.py download
python3 ros2/mecanum_social_grid/tools/ablation/thor_magni.py runs --split val
python3 ros2/mecanum_social_grid/tools/ablation/ablation.py --passes 3 --backend tensorrt \
  --manifest ~/social_eval/thor_magni_data/runs_val/manifests/thor_val.json
```

| Tập | Ngày ghi | Phiên |
|---|---|---:|
| train, Full52 và TUTR đã học | 12/05, 13/05 và 30/09/2022 | 32 |
| validation | 17/05/2022 | 10 |
| test | 18/05/2022 | 10 |

Chia theo ngày nên cũng là chia theo người. Cách chia này là của mã huấn luyện gốc (`thor52/data.py` trong `AI4Robotics`, commit `3f68d457`).
Trên validation, TUTR có FDE 27,1 cm khi chấm lại ở đây và 27,08 cm trong notebook gốc. Số cửa sổ nhiều hơn khoảng 6%
vì cách lấp chỗ mất marker khác bản gốc.

Quỹ đạo là của người thật. Vị trí robot, LiDAR và camera là mô phỏng theo đặc tính của robot, nên kết quả không thay cho thử nghiệm trên robot.
Mỗi phiên cho 4 đoạn 13 giây, một nửa chọn ngẫu nhiên, một nửa chọn ngẫu nhiên trong các đoạn có người rẽ. Không đoạn nào được chọn theo kết quả dự báo.
Khoảng tin cậy lấy lại mẫu theo phiên. Báo cáo và mọi dòng CSV ghi nhãn `THOR_MAGNI_CAM_BIEN_MO_PHONG`.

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

Chấm train + validation với 3 lần phát lại mỗi lượt, dùng cho bảng ablation trên Jetson:

```bash
python3 ros2/mecanum_social_grid/tools/ablation/ablation.py --manifest ~/dynamuhsim_data/manifests/v1.json --train --passes 3 --backend tensorrt
```

Với `--passes N`, công cụ không dùng `/perception/fused_objects` đã ghi. Mỗi lượt được phát N lần bằng `ros2 bag play --clock`,
chỉ gồm `/tf`, `/tf_static`, `/scan` và `/perception/human_detections`, qua đúng `dynamic_perception_node` và `sensor_fusion_node`
đã build trong `DYNAMUHSIM_WS`. Mọi cấu hình nhận cùng một chuỗi của từng lần phát. Phần này chạy theo thời gian thực: 100 lượt
20 giây, 3 lần, 2 lượt cùng lúc mất khoảng 80 phút (ước tính từ bag thử). Công cụ từ chối workspace build từ repo khác hoặc cũ hơn mã nguồn.

Chấm tập test, **một lần**, sau khi đã chọn xong model và mọi tham số:

```bash
python3 ros2/mecanum_social_grid/tools/ablation/ablation.py --manifest ~/dynamuhsim_data/manifests/v1.json --final
```

Không có `--final` thì công cụ không mở bag nào của tập test. Báo cáo của tập test ghi rõ trước đó đã chấm bao nhiêu lần
trong cùng thư mục kết quả.

| Tùy chọn | Mặc định | Ý nghĩa |
|---|---|---|
| `--train` | tắt | Chấm cả train lẫn validation. Không dùng cùng `--final` |
| `--passes` | 0 | Số lần phát lại mỗi lượt. 0 là dùng kết quả hợp nhất đã ghi trong bag |
| `--live-workers` | 2 | Số lượt phát lại cùng lúc |
| `--backend tensorrt` | `cpu` | Dùng TensorRT, chỉ có trên Jetson |
| `--drive diff_drive` | `mecanum` | Kiểu lái của robot ảo |
| `--seed` | 0 | Seed của nhiễu, mất khung và bootstrap |
| `--scene-every` | 2 | Cứ bao nhiêu giây trong bag thì bắt đầu một cảnh vòng kín |
| `--scene-seeds` | 1 | Số lần lặp mỗi cảnh với seed MPPI khác nhau |
| `--grid-delay-ms` | 20 | Trễ từ lúc node phát lưới đến lúc MPPI nhận. Đây là giả định, chưa đo trên robot |
| `--workers` | số nhân − 2, tối đa 8 | Số tiến trình chạy song song |
| `--output` | `<dữ liệu>/ablation/<manifest>_<tập>_<giờ>` | Phải là thư mục chưa có, công cụ không ghi đè |
| `--work` | tắt | Giữ kết quả trung gian ở thư mục này. Bị ngắt thì chạy lại đúng lệnh cũ để làm tiếp từ bước còn dở. Lệnh khác hoặc manifest khác bị từ chối |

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

1. **Bộ hợp nhất.** Các bảng chính dùng `/perception/fused_objects` đã ghi, hoặc các lần phát lại nếu có `--passes`. Phần độ bền thêm nhiễu và bỏ khung ở đầu vào thô,
   rồi chạy lại đúng mã C++ `SensorFusion`.
2. **Node dự báo.** Chạy node thật với đồng hồ lấy từ bag. E0 dùng script của `1678a65`, V4 dùng script của `9a2e09c`.
3. **Cùng cửa sổ.** Cửa sổ được chọn từ bag và vị trí chuẩn, không phụ thuộc model. Bảng chính chỉ gồm cửa sổ mà mọi cấu hình
   đều có dự báo. Số cửa sổ không có dự báo được báo riêng.
4. **Vòng kín.** MPPI và `SocialGridCritic` thật lái một robot ảo trong thời gian mô phỏng, qua cảnh có người đi đúng quỹ đạo chuẩn.
5. **Lịch sử từ vị trí chuẩn.** Full52 (E3, M3) và TUTR (M1, M4) chạy thêm một lần với mọi người nằm đúng ở vị trí chuẩn. Sai số còn lại
   là của model, không phải của cảm biến hay bộ hợp nhất.
6. **Khoảng tin cậy.** Bootstrap 2000 lần, mỗi lần lấy lại cả lượt chạy. Nhiều lần phát lại của một lượt vẫn chỉ là một lượt.
7. **Dao động.** Với `--passes` từ 2, báo cáo ghi hiệu giữa lần cao nhất và lần thấp nhất. Chênh lệch giữa hai model nhỏ hơn mức này
   thì không kết luận được.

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
chạy lại với bản ghi; `PipelineTests` chạy cả lệnh trên dữ liệu tổng hợp; `LiveTests` phát lại qua tracker và fusion thật, cần workspace của
`setup_social.sh`. Có thể chạy riêng từng lớp: `python3 .../check_ablation.py LiveTests`.
