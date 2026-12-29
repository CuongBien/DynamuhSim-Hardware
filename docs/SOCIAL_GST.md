# GST · Dự báo cả người robot mới thấy trong chốc lát

Nhánh `feat/social-gst` ghép Full52 với Gumbel Social Transformer ([Huang và cộng sự, IEEE RA-L 2022](https://arxiv.org/abs/2107.07056)):
`social_mode:=mppi social_profile:=gst social_planning:=predictive`.
`social_profile:=dual` chạy lại [V4](SOCIAL_V4.md), `social_profile:=near_far` chạy [gần và xa](GAN_XA.md).
**Chưa build engine trên Jetson, chưa chạy với camera thật, chưa lái robot thật.**

## Kết luận

@SUMMARY@

## Cách hoạt động trên robot

Phần cứng giữ nguyên: Jetson Orin Nano, D435i 640×480 ở 15 Hz, RPLIDAR C1, YOLO26n. MPPI, critic, bộ né V4 và tham số Nav2 không đổi.

1. Full52 dự báo 1,2 s đầu, bước 0,1 s, như V4.
2. [GST](../ros2/mecanum_social_grid/scripts/gst_core.py) dự báo tiếp tới 4,8 s, phủ hết 1,75 s của MPPI và 3,5 s của bộ né. Nó đọc 8 vị trí cách nhau 0,4 s
   **kèm mặt nạ**: bước nào camera và LiDAR không thấy người thì để trống, không nội suy qua khoảng trống trên 0,3 s.
3. Người vừa xuất hiện được mạng dự báo từ **0,4 s**, thay vì 0,7 s. Trước đó node dùng vận tốc của bộ hợp nhất như cũ.
4. Khi người bị che, dự báo tiếp tục từ lần đo thật cuối cùng, tối đa 0,5 s.
5. Người mới thấy tối đa 4 bước có vùng bất định riêng, @RATIO@. Bộ né V4 vì vậy biết mình chưa chắc về họ.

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

@DATA@

Kiểm tra đồng bộ, chạy tự động mỗi lần dựng dữ liệu:

- Số quỹ đạo test đầy đủ của ETH/UCY đúng bằng các bài báo: 181, 1.053, 24.334, 2.253 và 5.833.
- Không file nào và không người đang đi nào nằm ở hai phần train, validation, test của cùng một bài toán.
- **Cảnh `eth` có đồng hồ sai:** video bị tua nhanh, bước 0,4 s thật ra là 0,67 s ([SR-LSTM, CVPR 2019](https://arxiv.org/abs/1903.02793)). Tốc độ đi trung vị 2,49 m/s,
  sửa xong là 1,50 m/s. Benchmark giữ 0,4 s như các bài báo, mạng cho robot học bản đã sửa.
- SDD có xe đạp và ô tô. Mạng cho robot bỏ các đối tượng nhanh hơn 3 m/s.

## Kết quả trên benchmark chuẩn

@BENCH@

## Kiểm thử kỹ thuật cho robot

Phần này dùng **quỹ đạo người thật với cảm biến mô phỏng**, để kiểm mã chạy đúng trên robot và so các cấu hình. Không phải bằng chứng về độ an toàn.

@ROBOT@

## Thời gian tính

@LATENCY@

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

## Giới hạn

- Chưa có số đo nào từ camera của robot. Dữ liệu công khai đo bằng motion capture hoặc camera nhìn từ trên cao.
- Người trong dữ liệu không phản ứng với robot.
- Validation và test của THÖR-MAGNI đều quay trong một phòng, mỗi ngày 10 phiên.
@LIMITS@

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
