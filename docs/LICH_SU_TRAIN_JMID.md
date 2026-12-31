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
| JMID gốc của tác giả, 1.280 mẫu, 10 epoch | GPU Jetson | | 0,720 → 0,232 | |
| JMID gốc của tác giả, toàn bộ mẫu, log tới epoch 30/500 | Colab | | 0,257 → 0,102 | |

- "Đầu" là mốc 13 %, "cuối" là mốc 88 % thời gian. Mỗi số là trung bình từ mốc trước. Đoạn 88 đến 100 % không được ghi log.
- Trọng số của bản đang dùng khớp hoàn toàn với tệp mà lượt GPU lưu ra.
- JMID gốc còn vài lượt thử 1 đến 5 epoch với ít mẫu để kiểm tra mã, không vẽ.

## Hai loss

1. **Diffusion loss:** sai số bình phương giữa tương lai thật và tương lai mạng khôi phục từ bản đã thêm nhiễu.
2. **Energy loss:** khoảng cách từ các kịch bản tới đường đi thật, trừ nửa khoảng cách giữa các kịch bản với nhau. Mạng vừa phải đúng vừa không được gom các kịch bản vào một chỗ.

![Loss của bản đang dùng](train_jmid/1-loss-ban-dang-dung.png)

![Loss của bốn lượt](train_jmid/2-loss-moi-luot.png)

## Kết quả sau train

![Kết quả sau train](train_jmid/3-ket-qua-sau-train.png)

Log chỉ có loss trên tập train, không có loss validation theo từng mốc, nên đường loss không cho biết mạng có học vẹt hay không.
Vì vậy phải xem sai số trên dữ liệu mạng không được học ở hình này.

## JMID gốc

![Loss của JMID gốc](train_jmid/4-loss-jmid-goc.png)
