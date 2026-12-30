# Đo trên tập test công khai ETH: dự báo người và lái giữa người

**Phần lái chỉ là mô phỏng. Người trong bản ghi không thấy robot nên không né, vì vậy tỉ lệ chạm ở đây
chỉ để so các bản với nhau, không phải tỉ lệ va chạm của robot thật.**

**Kết luận**

- **Dự báo cả nhóm: JMID tốt nhất.** Sai số chung 0,46 m (trung bình) và 0,88 m (sau 4,8 giây), thấp hơn `dual` 20 % và 24 %, thấp hơn Near-Far 46 % và 50 %.
- **Dự báo một đường: JMID không hơn `dual`**, đều 0,60 m.
- **Phần xã hội của JMID có tác dụng.** Giấu mọi người khác đi thì sai số một đường tăng từ 0,60 lên 0,77 m, sai số chung cuối tăng từ 0,88 lên 1,27 m.
- **Lái: mọi bản có AI đều chạm người ít hơn bản không AI.** Trên 98 chuyến: không AI 54, `dual` 41, `jmid_risk` 38, Near-Far 33, **`jmid` 30**.
- **Ở nơi thoáng này `jmid_risk` không hơn `jmid`,** SPL thấp hơn 0,08. Ở góc khuất thì ngược lại: 13 so với 23 lần chạm trên 40 ([báo cáo trước](BAO_CAO_MAT_DAU.md)). Vậy nên chọn theo nơi chạy, chưa có bản nào nhất ở mọi nơi. Đo thêm trong một phòng có bàn và tường: [DO_TREN_THOR_MAGNI.md](DO_TREN_THOR_MAGNI.md).
- **So với JMID gốc:** trọng số mà tác giả công bố (học từ JRDB) sai nhiều hơn JMID của robot, 0,31 so với 0,24 m cho một đường và 0,23 so với 0,16 m cho cả nhóm, dự báo 2 giây. **Chưa kết luận được kiến trúc nào hơn,** vì mạng của robot học từ dữ liệu gần giống tập test hơn.

## Tập test

**BIWI Walking Pedestrians, cảnh `seq_eth`** (Pellegrini và cộng sự, ICCV 2009): camera nhìn từ trên xuống cửa một toà nhà của ETH Zürich,
360 người, 12,9 phút, toạ độ mét. [Tải từ ETH](https://data.vision.ee.ethz.ch/cvl/aem/ewap_dataset_full.tgz), SHA-256 `403f0afc…d203`, công cụ tự đối chiếu.

- **Vì sao chỉ cảnh này:** JMID và mạng xa của Near-Far đã học từ bốn cảnh còn lại của bộ ETH/UCY. Không bản nào học từ `eth`.
- **Giao thức khoá trước khi chạy** (mã SHA-256 của tệp: `c3f76879…e916`). Không chỉnh gì sau khi xem kết quả, mọi chỉ số đã hứa đều có trong [results.json](do_tren_eth/results.json).
- **Phải khai:** điểm của JMID trên `eth` từng được in ra lúc train, không dùng để chọn. Trọng số trộn của `dual` được khớp trên cả năm cảnh, gồm `eth`, nên `dual` có lợi thế nhỏ.

**Có hai bản sao của cảnh này.** Bản mà các bài báo dùng tính 10 khung hình là 0,4 giây, thật ra là 0,67 giây, nên người trong đó đi nhanh gấp 1,67 lần
([Zhang và cộng sự](https://arxiv.org/abs/1903.02793)). Tôi đo cả hai: bản **tốc độ thật** để kết luận, bản **của bài báo** để đặt cạnh số đã công bố.

## Các chỉ số

Nhìn 3,2 giây, dự báo 4,8 giây, 12 mốc cách nhau 0,4 giây, 20 đường mỗi mô hình. $\hat y^{k}_{i,t}$ là vị trí dự báo của người $i$ ở mốc $t$ trong mẫu $k$, $y_{i,t}$ là vị trí thật.

| Chỉ số | Công thức | Nghĩa | Nguồn |
|---|---|---|---|
| ADE | $\frac1T\sum_t\lVert \bar y_{i,t}-y_{i,t}\rVert$ | lệch trung bình của đường trung bình | [Social-GAN](https://arxiv.org/abs/1803.10892) |
| FDE | $\lVert \bar y_{i,T}-y_{i,T}\rVert$ | lệch ở mốc cuối | như trên |
| minADE, minFDE | $\min_k$ của ADE, FDE từng người | đường tốt nhất trong 20, mỗi người chọn riêng | như trên |
| JADE, JFDE | $\min_k \frac1N\sum_i$ của ADE, FDE | **một** mẫu phải đúng cho **cả nhóm** | [Weng 2023](https://arxiv.org/abs/2305.06292) |
| Trượt quá 2 m | minFDE > 2 m | cả 20 đường đều sai xa | [TrajNet++](https://arxiv.org/abs/2007.03639) |
| Dự báo người đâm nhau | tỉ lệ mẫu có $\lVert\hat y^k_i-\hat y^k_j\rVert<0{,}2$ m | thật là 0 % | Weng 2023 |
| NLL | $-\log \hat p_{\text{KDE}}(y)$, 200 mẫu | mật độ đặt ở chỗ thật, thấp là tốt | [Trajectron](https://arxiv.org/abs/1810.05993) |
| Trong vùng 80 % | tỉ lệ $y$ nằm trong elip 80 % | lý tưởng 80 % | hiệu chỉnh độ bất định |
| Thành công, chạm, quá giờ | tới đích trong 45 s, không chạm ai hay tường | | [Francis 2023](https://arxiv.org/abs/2306.16740), bảng I |
| SPL | $S\cdot L^*/\max(L,L^*)$ | thành công có tính độ vòng | như trên |
| Gần người dưới 0,5 m | tỉ lệ thời gian tâm tới tâm dưới 0,5 m (1 − PSC) | xâm phạm khoảng cách riêng | như trên |
| Sắp chạm trong 1 s | thời gian có TTC < 1 s, cả hai giữ nguyên vận tốc | | như trên |

Khoảng tin cậy 95 %: bootstrap theo khối 30 giây, vì các cửa sổ liền nhau không độc lập.
**Không đo được ở đây:** cảm giác khó chịu (cần khảo sát người thật) và người phải né robot (người ghi sẵn không phản ứng).

## Sai số dự báo, tốc độ thật

![Sai số dự báo](do_tren_eth/1-du-bao.png)

| | ADE | FDE | minADE | minFDE | JADE | JFDE | Trượt > 2 m | Đâm nhau | NLL | Trong vùng 80 % |
|---|---|---|---|---|---|---|---|---|---|---|
| Đi thẳng đều | 0,68 | 1,35 | 0,49 | 0,91 | 0,75 | 1,42 | 11,5 % | 10,6 % | 4,39 | 76 % |
| Social-STGCNN | 0,82 | 1,59 | 0,54 | 0,94 | 0,71 | 1,31 | 11,1 % | 7,7 % | 5,08 | 34 % |
| `dual` | **0,60** | **1,20** | 0,30 | 0,51 | 0,58 | 1,16 | 1,6 % | 7,2 % | **1,31** | **81 %** |
| Near-Far | 0,68 | 1,46 | 0,39 | 0,70 | 0,85 | 1,75 | **1,0 %** | **7,0 %** | 1,70 | 94 % |
| **JMID** | **0,60** | 1,30 | **0,28** | **0,44** | **0,46** | **0,88** | 1,1 % | 7,1 % | **1,31** | 87 % |
| JMID, giấu người khác | 0,77 | 1,75 | 0,32 | 0,53 | 0,61 | 1,27 | 2,4 % | 7,7 % | 1,55 | 86 % |

2313 dự báo của 255 người, cửa sổ có từ hai người. Đơn vị mét nếu không ghi khác. `jmid_risk` dùng đúng dự báo của JMID.

- JMID trừ `dual`: JADE −0,12 m (−0,15 đến −0,09), JFDE −0,28 m (−0,36 đến −0,18). ADE +0,00 m (−0,05 đến +0,06), tức là ngang nhau.
- JMID trừ JMID giấu người khác: ADE −0,17 m (−0,23 đến −0,10), JFDE −0,38 m (−0,49 đến −0,25).
  Trên bản sao của bài báo thì lợi ích này **chưa chứng minh được**: JFDE −0,07 m (−0,19 đến +0,03), chỉ có 44 người.
- **Điểm yếu chung:** mọi bản đều dự báo người đâm nhau khoảng 7 %, trong khi thật là 0 %. JMID không khá hơn ở điểm này.
- `dual` và Near-Far dự báo từng người riêng nên không có mẫu chung thật sự. Vì vậy JADE, JFDE vốn khó cho chúng.

## Robot đi giữa những người này

![Lái](do_tren_eth/2-lai.png)

Bốn tuyến 8 m qua giữa dòng người: xuôi, ngược, cắt ngang hai chiều. Mỗi tuyến xuất phát mỗi 30 giây, không bỏ cảnh nào: 98 chuyến mỗi bản.
Tường lấy từ bản đồ của tác giả. LiDAR, costmap, `collision_monitor`, phần hồi phục và MPPI là bản đang chạy trên robot; bản không AI cũng có đủ, chỉ thiếu dự báo người.

| | Không AI | `dual` | Near-Far | `jmid` | `jmid_risk` |
|---|---|---|---|---|---|
| Thành công | 45 % | 58 % | 66 % | **69 %** | 61 % |
| Robot chạm người | 55 % | 42 % | 34 % | **31 %** | 39 % |
| Chạm tường | 0 % | 0 % | 0 % | 0 % | 0 % |
| Quá 45 giây | 9 % | 4 % | 5 % | **3 %** | 6 % |
| SPL | 0,44 | 0,54 | 0,63 | **0,66** | 0,58 |
| Thời gian tới đích | 22,0 s | 23,3 s | 21,9 s | **21,9 s** | 22,7 s |
| Đứng yên | 2,9 s | 2,3 s | 2,0 s | **1,7 s** | **1,7 s** |
| Gần người dưới 0,5 m | 2,9 % | 2,2 % | 1,9 % | **1,6 %** | 1,8 % |
| Sắp chạm trong 1 s | 1,73 s | 1,33 s | 1,19 s | 1,09 s | **1,05 s** |
| Gia tốc trung bình (m/s²) | **0,59** | 0,67 | 0,61 | 0,62 | 0,65 |

So trên cùng cảnh, số trong ngoặc là khoảng tin cậy 95 %:

| Hiệu số | Robot chạm người (điểm %) | SPL |
|---|---|---|
| `jmid` − không AI | **−24** (−35 đến −15) | **+0,22** (+0,14 đến +0,32) |
| `jmid` − `dual` | **−11** (−21 đến −1) | **+0,11** (+0,02 đến +0,21) |
| `jmid` − Near-Far | −3 (−10 đến +3) | +0,03 (−0,03 đến +0,09) |
| `jmid_risk` − `jmid` | +8 (0 đến +17) | **−0,08** (−0,16 đến −0,00) |

- `jmid` và Near-Far **chưa phân biệt được** ở phần lái.
- Bản tốt nhất vẫn chạm người ở 30 trên 98 chuyến. Ở đây robot chạy tối đa 0,48 m/s, người đi khoảng 1,5 m/s và không né.

## So với số đã công bố, bản sao của bài báo

minADE / minFDE, 20 mẫu. Các bài báo đếm cửa sổ khác nhau, nên chỉ so được độ lớn. Tôi đếm mọi người có đủ 20 mốc: 364 dự báo, nhưng chỉ của **44 người**.

| Đã công bố | | Đo ở đây | |
|---|---|---|---|
| JMID gốc, 2 bước ([bài báo](https://arxiv.org/abs/2503.08858)) | 0,59 / 1,00 | **JMID của robot** | 0,51 / 0,80 |
| JMID gốc, 100 bước | 0,53 / 0,91 | Near-Far | 0,48 / 0,80 |
| Trajectron++ (cùng bài báo) | 0,53 / 0,92 | `dual` | 0,53 / 0,91 |
| AgentFormer (cùng bài báo) | 0,45 / 0,75 | Social-STGCNN | 0,76 / 1,33 |
| Social-STGCNN ([bài báo](https://arxiv.org/abs/2002.11927)) | 0,64 / 1,11 | Đi thẳng đều | 0,93 / 1,96 |

- Ở bản sao này JMID **không** rõ hơn Near-Far và `dual` về đường tốt nhất của từng người. Sai số chung cuối thì vẫn thấp hơn: 0,97 m so với 1,15 và 1,27 m.
- **Không tái lập được 0,64 / 1,11 của Social-STGCNN.** Trọng số tác giả công bố cho 0,73 / 1,22 bằng chính mã chấm nguyên gốc của họ, và 0,73 / 1,20 bằng công cụ này (cửa sổ từ hai người).
  Vậy cách chấm ở đây khớp với tác giả; [người khác cũng gặp số tương tự](https://github.com/abduallahmohamed/Social-STGCNN/issues/26).

## So với JMID gốc

**Tác giả chỉ công bố trọng số học từ JRDB và từ mô phỏng, dự báo 2 giây.** README của họ có nhắc trọng số cho ETH/UCY nhưng kho mã không có. Vì vậy phép so gồm hai phần.

### Phần 1: trọng số đã công bố, dùng nguyên trạng

![JMID gốc](do_tren_eth/3-jmid-goc.png)

| | ADE | FDE | minADE | minFDE | SADE | SFDE | Đâm nhau | NLL | Trong vùng 80 % |
|---|---|---|---|---|---|---|---|---|---|
| Đi thẳng đều | 0,29 | 0,48 | 0,22 | 0,34 | 0,29 | 0,47 | 6,7 % | 2,86 | 77 % |
| Near-Far | 0,26 | 0,43 | 0,16 | 0,23 | 0,25 | 0,43 | 3,5 % | −0,02 | 89 % |
| JMID gốc, học từ JRDB | 0,31 | 0,51 | 0,20 | 0,30 | 0,23 | 0,35 | 1,7 % | 7,29 | 24 % |
| iMID gốc, học từ mô phỏng | 0,58 | 1,06 | 0,43 | 0,74 | 0,46 | 0,82 | 1,3 % | 14,58 | 7 % |
| JMID gốc, học từ mô phỏng | 1,60 | 2,75 | 1,49 | 2,57 | 1,51 | 2,61 | 1,0 % | 18,05 | 5 % |
| **JMID của robot** | 0,24 | 0,40 | 0,12 | 0,16 | 0,16 | 0,24 | 1,1 % | −0,23 | 85 % |

2614 dự báo của 271 người, tốc độ thật, dự báo 2 giây. SADE, SFDE là sai số chung của những người trong vòng 3 m, theo định nghĩa của tác giả.
Số thô: [original-zeroshot.json](do_tren_eth/original-zeroshot.json).

- JMID của robot trừ JMID gốc (JRDB): ADE −0,07 m (−0,08 đến −0,05), SADE −0,07 m (−0,07 đến −0,06), SFDE −0,11 m (−0,13 đến −0,10).
- JMID gốc quá tự tin: chỉ 24 % vị trí thật nằm trong vùng 80 % của nó. Của robot là 85 %.
- JMID gốc dự báo cả nhóm tốt hơn Near-Far và đi thẳng đều, dù một đường thì không. Dự báo chung đúng là điểm mạnh của ý tưởng này.
- **Phép so này có lợi cho mạng của robot:** nó học từ bốn cảnh khác của chính bộ ETH/UCY và nhìn 3,2 giây. Mạng gốc học từ JRDB và nhìn 1,25 giây; vị trí mỗi 0,25 giây được nội suy từ bản ghi 0,4 giây.
- Hai bản học từ mô phỏng không hợp với người thật, nên chỉ để trong bảng cho đủ.
- Cỡ mạng: JMID gốc khoảng 7,26 triệu tham số, của robot 420.106, nhỏ hơn khoảng 17 lần.

### Phần 2: huấn luyện lại JMID gốc cho ETH, trên Colab

**Chưa có kết quả.** Đây mới là phép so kiến trúc công bằng: hai mạng học cùng bốn cảnh, dự báo 4,8 giây.
Cấu hình là của tác giả (500 epoch, Adam, 1e-4, lô 64). Khác một chỗ: tính bằng nửa độ chính xác cho nhanh; sai số học sau 40 bước như nhau (0,339 và 0,338).

[Mở notebook trên Colab](https://colab.research.google.com/github/CuongBien/DynamuhSim-Hardware/blob/df275318d5941e5a3d7cf09cfe81574f7ccf621e/docs/so_sanh_jmid_goc.ipynb), chọn GPU rồi *Run all*. Hết giờ thì lần sau chạy lại, nó học tiếp từ Google Drive.

**Đã đối chiếu với mã của tác giả:** cùng trọng số và cùng nhiễu, đường dự báo lệch nhau tối đa 3·10⁻⁶; bước huấn luyện cho cùng sai số (0,997637).

## Giới hạn

- Một cảnh, một góc máy, khoảng 260 người. Không suy ra cho nơi khác.
- Người không phản ứng với robot. Người thật có thể né, nên số chạm ở đây có thể cao hơn thực tế; cũng không đo được robot làm phiền họ bao nhiêu.
- SADE, SFDE và tỉ lệ đâm nhau trong 3 m được thêm sau khi khoá giao thức, chỉ để so với JMID gốc theo định nghĩa của tác giả.
- Vị trí người trong phần dự báo là vị trí ghi sẵn, không có lỗi camera. Phần lái có thêm nhiễu 3 cm, trễ 0,12 giây và che khuất.
- Chưa có kết quả nào trên robot thật.

## Làm lại

```bash
cd ros2/mecanum_social_grid/tools/ablation
python3 eth_benchmark.py download eth                       # tải và đối chiếu SHA-256
python3 eth_benchmark.py forecast eth                       # sai số dự báo
python3 eth_benchmark.py drive eth --program .../optimizer_probe --shard 0/4    # rồi 1/4, 2/4, 3/4
python3 eth_benchmark.py report eth                         # results.json, drives.csv
python3 jmid_original.py fetch goc && python3 jmid_original.py zeroshot goc      # JMID gốc, trọng số công bố
python3 ../../test/check_eth.py                             # thử công thức trên ví dụ biết trước đáp số
```

Từng chuyến: [drives.csv](do_tren_eth/drives.csv). Cột `ms_p95` đo lúc nhiều tiến trình chạy cùng lúc, đừng dùng để nói tốc độ. Mã: [eth_benchmark.py](../ros2/mecanum_social_grid/tools/ablation/eth_benchmark.py),
[jmid_original.py](../ros2/mecanum_social_grid/tools/ablation/jmid_original.py).
