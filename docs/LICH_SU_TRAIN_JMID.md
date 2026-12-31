# Lịch sử train JMID

`jmid` và `jmid_risk` dùng chung một mạng. `jmid_risk` không train lại mạng, chỉ hiệu chỉnh độ bất định, xem [JMID_RISK.md](JMID_RISK.md).
Số loss của các lượt có hình: [loss.csv](train_jmid/loss.csv).

## Các lượt train

| Lượt | Máy | Bước tại mốc 88 %, giai đoạn 1 + 2 | Loss giai đoạn 1, đầu → cuối | Loss giai đoạn 2, đầu → cuối |
|---|---|---|---|---|
| **Bản đang dùng**, 420.106 tham số | GPU Jetson | 8.662 + 6.163 | 0,417 → 0,331 | 1,189 → 1,128 |
| Cùng mạng | CPU Jetson | 1.269 + 921 | 0,589 → 0,375 | 1,269 → 1,195 |
| Dự báo từng người riêng | CPU Jetson | 1.264 + 929 | 0,588 → 0,378 | 1,258 → 1,231 |
| Mạng nhỏ, 150.218 tham số | CPU Jetson | 2.241 + 1.508 | 0,548 → 0,362 | 1,250 → 1,204 |
| Mạng rộng, 901.770 tham số | GPU Jetson | dừng trước mốc đầu tiên | không có | không có |
| Chạy kiểm tra `train_jmid.py`, 0,4 + 0,4 phút | GPU Jetson | không lưu + 227 | không lưu | 1,339 (mốc 38 %) → 1,271 |
| JMID gốc của tác giả, chạy thử 1.280 mẫu, 10 epoch | GPU Jetson | | 0,720 → 0,232 | |
| **JMID gốc của tác giả, đủ 500/500 epoch**, 37.796 mẫu | GPU Colab (L4) | | 0,257 → 0,081 | |

- Với mạng của nhóm, "đầu" là mốc 13 %, "cuối" là mốc 88 % thời gian. Mỗi số là trung bình từ mốc trước. Đoạn 88 đến 100 % không được ghi log.
- Với JMID gốc, "đầu" là epoch 1, "cuối" là epoch cuối. Loss của nó là sai số của nhiễu, khác công thức với hai loss bên dưới.
- Trọng số của bản đang dùng khớp hoàn toàn với tệp mà lượt GPU lưu ra.
- JMID gốc còn vài lượt thử 1 đến 5 epoch với ít mẫu để kiểm tra mã, không vẽ.

## Hai loss

1. **Diffusion loss:** sai số bình phương giữa tương lai thật và tương lai mạng khôi phục từ bản đã thêm nhiễu.
2. **Energy loss:** khoảng cách từ các kịch bản tới đường đi thật, trừ nửa khoảng cách giữa các kịch bản với nhau. Mạng vừa phải đúng vừa không được gom các kịch bản vào một chỗ.

![Loss của bản đang dùng](train_jmid/1-loss-ban-dang-dung.png)

![Loss của bốn lượt](train_jmid/2-loss-moi-luot.png)

## Train lại, ghi loss từng bước

Log cũ chỉ có 7 mốc mỗi giai đoạn, gộp chung hai bộ dữ liệu. [train_jmid_colab.ipynb](train_jmid_colab.ipynb) train lại trên Colab
và ghi loss **từng bước**, tách riêng THÖR-MAGNI và ETH/UCY, kèm loss trên dữ liệu không được học. Code: [train_jmid_log.py](../ros2/mecanum_social_grid/tools/train_jmid_log.py).

- Lượt train ra bản đang dùng chỉ khoảng 25 + 7 epoch. Muốn trục dài hơn thì tăng số epoch trong ô cấu hình, không đổi nhãn của hình cũ.
- [train.npz](train_jmid/train.npz): vị trí người 10 Hz của 32 phiên thuộc ba ngày train, trích từ [THÖR-MAGNI v2.0](https://zenodo.org/records/13865754), CC BY 4.0.

## Kết quả sau train

![Kết quả sau train](train_jmid/3-ket-qua-sau-train.png)

Log chỉ có loss trên tập train, không có loss validation theo từng mốc, nên đường loss không cho biết mạng có học vẹt hay không.
Vì vậy phải xem sai số trên dữ liệu mạng không được học ở hình này.

## JMID gốc, 500 epoch

Cấu hình ETH của tác giả, train trên Colab. Sai số trên ETH, dự báo tới 4,8 s, 2.614 dự báo của 271 người, tốc độ thật (m):

| | ADE | FDE | minADE20 | minFDE20 |
|---|---|---|---|---|
| JMID gốc, epoch 196 | 0,884 | 1,852 | 0,433 | 0,770 |
| JMID gốc, epoch 500 | 0,903 | 1,879 | 0,433 | 0,794 |
| JMID của nhóm | 0,612 | 1,329 | 0,286 | 0,453 |

- Từ epoch 196 tới 500, loss train vẫn giảm nhưng sai số trên ETH không giảm thêm.
- JMID của nhóm học thêm dữ liệu THÖR-MAGNI và có nhiễu cảm biến khi train, nên đây không phải so sánh riêng kiến trúc mạng.
- Hình có số từ epoch 1 đến 190 và epoch 500. Nét đứt là đoạn chưa lấy được số, không phải số đo.

![Loss của JMID gốc](train_jmid/4-loss-jmid-goc.png)
