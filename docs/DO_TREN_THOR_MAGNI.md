# Đo trên THÖR-MAGNI: dự báo người và lái giữa người

**Phần lái chỉ là mô phỏng. Người trong bản ghi không thấy robot nên không né, vì vậy tỉ lệ chạm ở đây
chỉ để so các bản với nhau, không phải tỉ lệ va chạm của robot thật.**

**Đây là ngày validation (17/05), không phải tập test khoá (18/05).** Không mạng nào học từ ngày này, nhưng nó đã được xem nhiều lần trong lúc phát triển.
Phép thử mù là [cảnh ETH](DO_TREN_ETH.md).

**Kết luận**

- **Dự báo: JMID tốt nhất, hơn rõ rệt.** ADE 0,90 m, Near-Far 1,24 m, `dual` 1,27 m. Sai số cả nhóm sau 4,8 giây 1,58 m, so với 2,60 và 2,51 m.
- **Hơn nhiều nhất khi người rẽ hoặc dừng:** FDE khi rẽ 2,58 m so với 4,52 m của Near-Far, khi dừng 1,43 so với 2,49 m.
- **Phần xã hội có tác dụng:** cho JMID thấy người khác thì FDE giảm từ 2,50 xuống 1,88 m.
- **Lái: dự báo tốt hơn chưa đổi thành ít chạm hơn.** Trên 134 chuyến, robot chạm người: không AI 90, `dual` 79, `jmid_risk` 73, `jmid` 69, **Near-Far 65**.
  `jmid` và Near-Far chưa phân biệt được. Cộng với 98 chuyến ở [ETH](DO_TREN_ETH.md), hai bản ngang nhau: 99 và 98 lần chạm trên 232 chuyến. Khớp với kết luận trước đây: nút thắt nằm ở bộ né, không ở mạng dự báo.
- **`jmid_risk` không hơn `jmid`:** số lần chạm chưa phân biệt được, chậm hơn 1,8 giây và ở gần người lâu hơn.
- **Mọi bản có AI đều chạm người ít hơn bản không AI.**

## Dữ liệu

**[THÖR-MAGNI v2.0](https://zenodo.org/records/13865754)** (CC BY 4.0): người thật đi trong một phòng có bàn, tường và robot, đo bằng motion capture 100 Hz.
Ngày 17/05/2022 có 10 phiên, mỗi phiên khoảng 4 phút, 7 người đeo mũ đo, 5 kịch bản:

| Kịch bản | Có gì |
|---|---|
| 1A, 1B | Người đi lại giữa các điểm hẹn; 1B thêm vạch trên sàn và lối đi một chiều |
| 2 | Thêm người bê hộp, xô và cùng đẩy một vật lớn |
| 3A, 3B | Như 2, có robot của tác giả chạy trong phòng theo hai kiểu lái |

- **Các mạng đã học gì:** Near-Far và JMID học các ngày 12/05, 13/05, 30/09 của bộ này cùng ETH/UCY. Mạng xa của `dual` chỉ học ETH/UCY. Social-STGCNN là trọng số ETH của tác giả.
  Vậy Near-Far và JMID đã quen kiểu đi trong căn phòng này, `dual` thì chỉ mạng gần đã quen.
- **Giao thức khoá trước khi chạy:** [GIAO_THUC.md](do_tren_thor/GIAO_THUC.md), SHA-256 `00ccbc0b…a943`. Không chỉnh gì sau khi xem kết quả.
- **Lỗi có sẵn trong bản ghi:** khi mũ của một người mất gần hết điểm mốc, hệ thống đo gán nhầm nó sang mũ người khác, hai người dính làm một trong 1 đến 3 giây.
  Tôi thấy lỗi này sau khi chạy, nên bảng chính vẫn để nguyên theo giao thức và có thêm bảng chỉ gồm cửa sổ sạch.

Công thức từng chỉ số và nguồn bài báo: [DO_TREN_ETH.md](DO_TREN_ETH.md#các-chỉ-số).

## Sai số dự báo

![Sai số dự báo](do_tren_thor/1-du-bao.png)

Nhìn 3,2 giây, dự báo 4,8 giây, 20 đường mỗi mô hình. 37.004 dự báo, đơn vị mét nếu không ghi khác. `jmid_risk` dùng đúng dự báo của JMID.

| | ADE | FDE | minADE | minFDE | JADE | JFDE | Trượt > 2 m | Đâm nhau | NLL | Trong vùng 80 % |
|---|---|---|---|---|---|---|---|---|---|---|
| Đi thẳng đều | 1,37 | 3,08 | 1,08 | 2,42 | 1,30 | 2,86 | 47,6 % | 5,6 % | 9,14 | 44 % |
| Social-STGCNN | 1,39 | 2,94 | 1,07 | 2,19 | 1,29 | 2,67 | 44,5 % | 5,8 % | 9,05 | 22 % |
| `dual` | 1,27 | 2,85 | 0,71 | 1,44 | 1,15 | 2,51 | 24,5 % | **5,3 %** | 3,72 | 56 % |
| Near-Far | 1,24 | 2,73 | 0,61 | 1,10 | 1,25 | 2,60 | 11,6 % | 5,4 % | 2,33 | 80 % |
| **JMID** | **0,90** | **1,88** | **0,43** | **0,69** | **0,81** | **1,58** | **5,3 %** | 6,2 % | **1,45** | 81 % |
| JMID, giấu người khác | 1,15 | 2,50 | 0,56 | 1,01 | 1,01 | 2,10 | 13,7 % | 5,6 % | 2,11 | 70 % |

Hiệu số trên cùng cửa sổ, trong ngoặc là khoảng tin cậy 95 % theo phiên:

| JMID trừ | ADE | FDE | JADE | JFDE |
|---|---|---|---|---|
| `dual` | −0,37 m (−0,39 đến −0,36) | −0,97 m (−1,01 đến −0,93) | −0,34 m (−0,36 đến −0,33) | −0,92 m (−0,96 đến −0,89) |
| Near-Far | −0,35 m (−0,36 đến −0,33) | −0,84 m (−0,89 đến −0,79) | −0,44 m (−0,45 đến −0,42) | −1,02 m (−1,06 đến −0,98) |
| JMID, giấu người khác | −0,25 m (−0,26 đến −0,24) | −0,62 m (−0,65 đến −0,58) | −0,21 m (−0,22 đến −0,19) | −0,52 m (−0,55 đến −0,49) |

### Theo kiểu chuyển động, sai số ở mốc 4,8 giây (FDE, m)

![Theo kiểu chuyển động](do_tren_thor/2-chuyen-dong.png)

| | Đi thẳng | Rẽ từ 45° | Dừng lại | Còn lại |
|---|---|---|---|---|
| Đi thẳng đều | 1,40 | 5,43 | 3,68 | 2,70 |
| Social-STGCNN | 1,87 | 4,66 | 2,75 | 2,74 |
| `dual` | 1,41 | 4,91 | 3,14 | 2,57 |
| Near-Far | 1,65 | 4,52 | 2,49 | 2,51 |
| **JMID** | **1,24** | **2,58** | **1,43** | **1,99** |
| JMID, giấu người khác | 1,68 | 3,87 | 1,91 | 2,43 |

### Theo kịch bản, sai số cả nhóm ở mốc 4,8 giây (JFDE, m)

| | 1A | 1B | 2 | 3A | 3B |
|---|---|---|---|---|---|
| Đi thẳng đều | 2,77 | 2,87 | 2,85 | 2,87 | 2,91 |
| Social-STGCNN | 2,58 | 2,68 | 2,69 | 2,72 | 2,67 |
| `dual` | 2,40 | 2,48 | 2,54 | 2,57 | 2,53 |
| Near-Far | 2,50 | 2,60 | 2,60 | 2,66 | 2,64 |
| **JMID** | **1,52** | **1,58** | **1,57** | **1,64** | **1,60** |
| JMID, giấu người khác | 2,01 | 2,06 | 2,10 | 2,19 | 2,13 |

### Chỉ các cửa sổ sạch

28.425 trên 37.004 dự báo: không cặp nào gần dưới 0,2 m, không ai nhanh hơn 3 m/s.

| | ADE | FDE | JADE | JFDE | Đâm nhau |
|---|---|---|---|---|---|
| Đi thẳng đều | 1,29 | 2,93 | 1,23 | 2,71 | 5,1 % |
| Social-STGCNN | 1,33 | 2,84 | 1,23 | 2,58 | 5,2 % |
| `dual` | 1,21 | 2,75 | 1,10 | 2,41 | **4,7 %** |
| Near-Far | 1,18 | 2,60 | 1,18 | 2,49 | 4,9 % |
| **JMID** | **0,85** | **1,81** | **0,77** | **1,51** | 5,4 % |
| JMID, giấu người khác | 1,10 | 2,41 | 0,97 | 2,03 | 5,1 % |

- Thứ hạng ADE, FDE, JADE và JFDE giữa JMID, `dual` và Near-Far không đổi.
- **Điểm yếu của JMID:** nó dự báo người đâm nhau nhiều hơn `dual` +0,7 điểm % (+0,6 đến +0,9) và Near-Far +0,5 điểm % (+0,3 đến +0,7). Trong các cửa sổ sạch, thật là 0 %.

## Robot đi trong căn phòng này

![Lái](do_tren_thor/3-lai.png)

134 chuyến mỗi bản: dọc phòng 8 m và ngang phòng 5,5 m, mỗi tuyến hai chiều, xuất phát mỗi 60 giây, không bỏ cảnh nào.
Tường, bàn và robot đứng yên lấy từ bản đồ của tác giả. LiDAR, costmap, `collision_monitor`, phần hồi phục và MPPI là bản đang chạy trên robot; bản không AI cũng có đủ, chỉ thiếu dự báo người.

| | Không AI | `dual` | Near-Far | JMID | `jmid_risk` |
|---|---|---|---|---|---|
| Thành công | 33 % | 41 % | **51 %** | 49 % | 46 % |
| Robot chạm người | 67 % | 59 % | **49 %** | 51 % | 54 % |
| Chạm tường, bàn | 0 % | 0 % | 0 % | 0 % | 0 % |
| Quá 45 giây | 10 % | 9 % | **4 %** | **4 %** | 5 % |
| SPL | 0,31 | 0,37 | **0,47** | 0,44 | 0,41 |
| Thời gian tới đích (s) | 22,6 | 23,6 | 20,6 | **20,4** | 22,3 |
| Đứng yên (s) | 4,3 | 3,1 | 2,1 | **1,7** | 2,3 |
| Gần người dưới 0,5 m | 4,1 % | 3,5 % | 3,0 % | **2,7 %** | 3,2 % |
| Sắp chạm trong 1 s (s) | 2,14 | 1,74 | 1,40 | **1,29** | 1,44 |
| Gia tốc trung bình (m/s²) | **0,59** | 0,76 | 0,65 | 0,66 | 0,70 |

So trên cùng cảnh, in đậm khi khoảng tin cậy 95 % không chứa 0:

| Hiệu số | Robot chạm người (điểm %) | Thành công (điểm %) | SPL |
|---|---|---|---|
| `jmid` − không AI | **−15,7 (−22,8 đến −8,3)** | **+15,7 (+8,3 đến +22,8)** | **+0,13 (+0,06 đến +0,19)** |
| `jmid` − `dual` | **−7,5 (−13,3 đến −2,3)** | **+7,5 (+2,3 đến +13,3)** | **+0,07 (+0,02 đến +0,13)** |
| `jmid` − Near-Far | +3,0 (−2,2 đến +8,2) | −3,0 (−8,2 đến +2,2) | −0,03 (−0,07 đến +0,02) |
| `jmid_risk` − `jmid` | +3,0 (−7,4 đến +12,0) | −3,0 (−12,0 đến +7,4) | −0,03 (−0,11 đến +0,06) |
| `jmid_risk` − Near-Far | +6,0 (−5,9 đến +16,4) | −6,0 (−16,4 đến +5,9) | −0,05 (−0,15 đến +0,05) |

| Robot chạm người | Không AI | `dual` | Near-Far | JMID | `jmid_risk` |
|---|---|---|---|---|---|
| Dọc phòng, sang phải | 72 % | 57 % | 62 % | 68 % | 68 % |
| Dọc phòng, sang trái | 79 % | 68 % | 56 % | 59 % | 59 % |
| Ngang phòng, lên | 57 % | 50 % | 37 % | 43 % | 50 % |
| Ngang phòng, xuống | 57 % | 60 % | 33 % | 30 % | 37 % |

- `jmid` và Near-Far đều hơn `dual`: ít chạm hơn, tới đích nhanh hơn khoảng 3 giây.
- `jmid_risk` trừ `jmid`: thời gian tới đích +1,8 giây (+0,9 đến +3,0), thời gian gần người dưới 0,5 m +0,5 điểm % (+0,1 đến +0,8), gia tốc cũng cao hơn.
- Bản tốt nhất vẫn chạm người ở gần nửa số chuyến. Phòng rộng 18 × 7 m có 7 người đi lại liên tục và không ai né robot.

## JMID gốc của tác giả

![JMID gốc](do_tren_thor/4-jmid-goc.png)

Trọng số học từ JRDB, dùng nguyên trạng, dự báo 2 giây. Mỗi bốn cửa sổ lấy một: 9.274 dự báo.
Hai bản học từ mô phỏng không hợp với người thật ở ETH nên không chạy lại.

| | ADE | FDE | minADE | minFDE | SADE | SFDE | Đâm nhau | NLL | Trong vùng 80 % |
|---|---|---|---|---|---|---|---|---|---|
| Đi thẳng đều | 0,44 | 0,83 | 0,32 | 0,59 | 0,36 | 0,67 | 3,2 % | 6,13 | 55 % |
| Near-Far | 0,40 | 0,78 | 0,22 | 0,35 | 0,31 | 0,55 | 2,9 % | 0,44 | 85 % |
| JMID gốc, học từ JRDB | 0,45 | 0,85 | 0,30 | 0,53 | 0,34 | 0,61 | 2,0 % | 6,62 | 23 % |
| **JMID của robot** | **0,32** | **0,59** | **0,16** | **0,23** | **0,21** | **0,35** | 1,9 % | **−0,33** | 86 % |

- JMID của robot trừ JMID gốc (JRDB): ADE −0,13 m (−0,14 đến −0,13), SADE −0,13 m (−0,14 đến −0,12), SFDE −0,27 m (−0,28 đến −0,25).
- **Phép so này có lợi cho mạng của robot,** nhiều hơn cả ở ETH: nó đã học những ngày khác trong chính căn phòng này, mạng gốc thì chưa. Đừng kết luận kiến trúc nào hơn từ bảng này.

## So với số đã công bố

Nhóm tác giả THÖR-MAGNI ([arXiv 2510.03776](https://arxiv.org/abs/2510.03776), bảng I) công bố ADE / FDE của một đường ở kịch bản 2: Transformer 0,72 / 1,39, LSTM (RED) 0,74 / 1,41, có thêm vai trò từng người 0,67 / 1,29.
JMID ở đây: 0,89 / 1,88 trên cùng kịch bản. **Không so trực tiếp được:** họ chia ngẫu nhiên 90/10 trong cùng bản ghi và đưa vị trí tuyệt đối trong phòng vào mạng, nên mạng biết trước các điểm hẹn.
Ở đây chia theo ngày và không mạng nào biết vị trí trong phòng.

## Giới hạn

- Chỉ 7 người, một căn phòng, một ngày. Khoảng tin cậy lấy theo 10 phiên của cùng 7 người đó nên có thể hẹp hơn thực tế.
- Người đi theo kịch bản giữa các điểm hẹn, không giống người ở nơi công cộng.
- Người không phản ứng với robot. Trong 3A, 3B robot của tác giả không có trong mô phỏng, dù người trong bản ghi có né nó.
- Phần dự báo dùng vị trí thật, không có lỗi camera. Phần lái có nhiễu 3 cm, trễ 0,12 giây và che khuất.
- Chưa có kết quả nào trên robot thật.

## Làm lại

```bash
cd ros2/mecanum_social_grid/tools/ablation
python3 thor_magni.py download                               # quỹ đạo, khoảng 1 GB, đối chiếu CRC-32
python3 thor_benchmark.py download thor                      # bản đồ phòng
python3 thor_benchmark.py forecast thor --shard 0/3          # rồi 1/3, 2/3
python3 thor_benchmark.py drive thor --program .../optimizer_probe --shard 0/4    # rồi 1/4, 2/4, 3/4
python3 thor_benchmark.py original thor --original goc       # JMID gốc, sau khi chạy jmid_original.py fetch goc
python3 thor_benchmark.py report thor                        # results.json, drives.csv
python3 ../../test/check_thor.py                             # thử cửa sổ, kiểu chuyển động, người mất dấu
```

Số thô: [results.json](do_tren_thor/results.json), từng chuyến: [drives.csv](do_tren_thor/drives.csv).
Cột `ms_p95` đo lúc nhiều tiến trình chạy cùng lúc, đừng dùng để nói tốc độ.
Mã: [thor_benchmark.py](../ros2/mecanum_social_grid/tools/ablation/thor_benchmark.py).
