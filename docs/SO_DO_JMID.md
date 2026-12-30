# Sơ đồ và công thức của JMID xét rủi ro

Tài liệu cho thuyết trình. Mỗi hình có bản PNG và SVG trong [so_do_jmid/](so_do_jmid/), khổ 16:9.
Sơ đồ của hai bản kia: [`dual` và Near-Far](SO_DO_DUAL_NEAR_FAR.md).
Mọi con số lấy từ mã và tệp mạng đang chạy ở nhánh này. **Kết quả chỉ từ mô phỏng và dữ liệu ghi sẵn, chưa có người thật.**

## 1. Pipeline

![Pipeline](so_do_jmid/1-pipeline.png)

Một câu: camera và LiDAR cho biết ai đang ở đâu, JMID vẽ 20 tương lai của cả nhóm, MPPI chọn đường ít nguy hiểm nhất qua các tương lai đó,
lớp an toàn kiểm tra lần cuối rồi mới tới bánh xe.

## 2. Mạng neural

![Mạng JMID](so_do_jmid/2-mang-jmid.png)

**Đầu vào** của mỗi người là 29 số: 7 vận tốc cách nhau 0,1 s, 7 vận tốc cách nhau 0,4 s (mỗi vận tốc 2 số) và tốc độ.
Tất cả xoay về hướng người đó đang đi, nên mạng không cần học lại cho từng hướng.
**Mỗi cặp người** có 9 số: vị trí, hướng và vận tốc của người kia nhìn từ người này (2 + 2 + 2), khoảng cách, nghịch đảo khoảng cách, và có phải chính mình không.

Vận tốc hiện tại, khớp bình phương tối thiểu trên 8 vị trí gần nhất:

```math
\mathbf v_n=\sum_{k=0}^{7}\frac{k-3.5}{4.2}\,\mathbf p_n(k)
```

### Một lớp chú ý

![Lớp chú ý](so_do_jmid/3-lop-chu-y.png)

```math
A_{nm}=\operatorname{softmax}_m\!\left(\frac{\mathbf q_n\cdot(\mathbf k_m+\mathbf k^e_{nm})}{\sqrt{24}}\right),\qquad
\mathbf z_n=\sum_m A_{nm}\,(\mathbf v_m+\mathbf v^e_{nm})
```

### Trọng số

![Trọng số](so_do_jmid/4-trong-so.png)

| Khối | Cách tính | Tham số |
|---|---|---|
| Mã hoá quá khứ | (29·192 + 192) + (192·96 + 96) | 24.288 |
| Mã hoá quan hệ | (9·96 + 96) + (96·96 + 96) | 10.272 |
| 4 lớp chú ý | 4 × 93.408 | 373.632 |
| Nhiễu vào | 10·96 + 96 | 1.056 |
| Bảng số bước | 101·96 | 9.696 |
| Chuẩn hoá và đầu ra | 192 + (96·10 + 10) | 1.162 |
| **Tổng** | | **420.106** |

Mỗi lớp chú ý: q 9.312, k và v 18.624, k và v của cạnh 18.624, đầu ra 9.312, MLP 37.152, hai LayerNorm 384.
89 % tham số nằm ở phần người này nhìn người kia. Ma trận PCA cố định, không tính là tham số.

## 3. Khuếch tán

![Khuếch tán](so_do_jmid/5-khuech-tan.png)

**Mạng học gì:** phần lệch khỏi đi thẳng, nén còn 10 số. $\mathbf B$ là ma trận PCA, $\mathbf R_n$ xoay về hướng đi.

```math
\hat{\mathbf y}_n(t)=\mathbf p_n+\mathbf v_n t+\mathbf R_n(\hat{\mathbf x}_0\mathbf B)_t
```

**Thêm nhiễu**, 100 bước, $\beta$ từ 0,0001 đến 0,05:

```math
\mathbf x_t=\sqrt{\bar\alpha_t}\,\mathbf x_0+\sqrt{1-\bar\alpha_t}\,\boldsymbol\epsilon,\qquad \bar\alpha_t=\prod_{i\le t}(1-\beta_i)
```

**Khử nhiễu** bằng DDIM, 2 bước 100 → 50 → 0, với $\bar\alpha_{100}=0{,}078$ và $\bar\alpha_{50}=0{,}534$:

```math
\mathbf x_{50}=\sqrt{\bar\alpha_{50}}\,\hat{\mathbf x}_0(\mathbf x_{100})+\sqrt{\frac{1-\bar\alpha_{50}}{1-\bar\alpha_{100}}}\left(\mathbf x_{100}-\sqrt{\bar\alpha_{100}}\,\hat{\mathbf x}_0(\mathbf x_{100})\right),\qquad \hat{\mathbf x}=\hat{\mathbf x}_0(\mathbf x_{50})
```

**Train giai đoạn 1**, 12 phút trên GPU của Orin Nano: $\mathcal L_1=\mathbb E\,\lVert\hat{\mathbf x}_0(\mathbf x_t,t)-\mathbf x_0\rVert^2$.

**Train giai đoạn 2**, 14 phút, energy score, tính cho cả cảnh và cho từng người (trọng số 0,5):

```math
\mathcal L_2=\mathbb E\lVert\hat{\mathbf Y}-\mathbf Y\rVert-\tfrac12\,\mathbb E\lVert\hat{\mathbf Y}-\hat{\mathbf Y}'\rVert
```

Vế đầu kéo kịch bản về sự thật, vế sau đẩy các kịch bản ra xa nhau. Thiếu vế sau, 20 kịch bản dồn vào một chỗ và robot quá tự tin.

## 4. Rủi ro và MPPI

![Rủi ro và MPPI](so_do_jmid/6-rui-ro-mppi.png)

**Mức nguy hiểm** của một người trong kịch bản $s$ tại thời điểm $t$, $d$ là khoảng cách robot tới người:

```math
h=\Big[0{,}1\,\Phi\!\Big(\tfrac{0{,}65-d}{\sigma_t}\Big)+0{,}9\,g_v\,g_r\,\Phi\!\Big(\tfrac{0{,}45-d}{\sigma_t}\Big)\Big]e^{-0{,}3\max(0,\,t-1{,}5)},\qquad \sigma_t=0{,}066+0{,}143\,t
```

- $g_v=0{,}4+0{,}6\min(1,\,|\Delta\mathbf v|^2/1{,}4^2)$: áp sát càng nhanh càng nặng.
- $g_r=0{,}4+0{,}6\min(1,\,v_{robot}/0{,}2)$: robot đang chạy mà chạm người thì nặng hơn khi đang đứng.
- $\Phi$ là hàm phân phối chuẩn. $\sigma_t$ đo từ sai số thật của dự báo, không đặt tay.
- Mỗi kịch bản lấy giá trị lớn nhất theo người và thời gian.

**Gộp 20 kịch bản.** Gần (đến 1,5 s) lấy trung bình 25 % xấu nhất, tức 5 kịch bản. Xa (1,5 đến 3,5 s) lấy trung bình tất cả,
và giảm bớt nếu robot vẫn còn lối tránh khi chờ nhìn rõ hơn:

```math
R_1=\operatorname{CVaR}_{25\%}(h_1,\dots,h_{20}),\qquad R_2=\tfrac1{20}\sum_s h_s
```

**Kế hoạch né:** 13 độ lệch ngang × 6 mức tốc độ, bỏ lối có vật cản, rồi lấy $\min\;E+6\,(R_1+R_2-R_1R_2)$.
$E$ là công né: 0,5 cho mỗi mét lệch, tối đa 1,0 khi giảm tốc, 0,4 cho mỗi mét đổi ý. Chỉ bắt đầu né khi $R_1\ge0{,}3$, hoặc $R_2\ge0{,}2$ kéo dài 0,6 s.

**MPPI** thử 400 quỹ đạo dài 1,75 s, lặp 3 lần, $\lambda=0{,}14$ (Nav2 cộng thêm một phần nhỏ cho công điều khiển):

```math
\mathbf u=\sum_k w_k\mathbf u_k,\qquad w_k=\frac{e^{-J_k/\lambda}}{\sum_j e^{-J_j/\lambda}},\qquad J_k=J_{Nav2}+8\,\big(J_{\text{bám kế hoạch}}+12\,P_k\big)
```

```math
P_k=\tfrac12\,\overline{P_{k,s}}+\tfrac12\operatorname{CVaR}_{25\%}(P_{k,s})
```

$P_{k,s}$ là mức gần người của quỹ đạo $k$ trong kịch bản $s$.

| Trọng số của Nav2 | |
|---|---|
| Quay mặt theo đường | 18 |
| Bám tiến độ đường đi | 12 |
| Tới đích, ưu tiên đi thẳng | 8 và 8 |
| Bám sát đường | 6 |
| Tránh xoay thừa | 5 |
| Vật cản, giới hạn chuyển động | 4 và 4, chạm vật cản 1.000.000 |

## 5. Nhớ người bị che khuất

Người đang đi mà mất dấu lúc $t_0$ vẫn được chờ ở $\hat{\mathbf y}_n(t-t_0)$ của dự báo cuối, tối đa 2,5 s. Xoá ngay khi LiDAR nhìn xuyên qua chỗ đó hai lần liên tiếp.
Số đo: [BAO_CAO_MAT_DAU.md](BAO_CAO_MAT_DAU.md).

## 6. Phần nào là của bài báo, phần nào làm riêng

| Lấy ý tưởng từ [SICNav-Diffusion](https://arxiv.org/abs/2503.08858) | Làm riêng ở đây | Số đo |
|---|---|---|
| Một quá trình khuếch tán cho cả nhóm | Mỗi người một token thay cho một token mỗi mốc thời gian | 0,42 triệu tham số thay cho 7,08 triệu. 12 người: 1,7 ms thay cho 66 ms |
| 100 bước nhiễu, DDIM 2 bước, 20 kịch bản | Nén chuyển động còn 10 số, theo hướng đi của từng người | Giữ 99,9 % biến thiên, sai số khôi phục 3,7 cm |
| | Giai đoạn train thứ hai với energy score | Kịch bản gần nhất ở 4,8 s: 92 → 74 cm. Sai số chia độ trải: 2,2 → 1,3, lý tưởng là 1 |
| | Hiệu chỉnh độ bất định | Lệch trung bình 17,5 → 4,7 điểm |
| MPC hai tầng (không dùng) | Đưa cả 20 kịch bản vào MPPI của Nav2, xét rủi ro bằng CVaR | Xem dưới |
| | Nhớ người bị che khuất | Người bước ra từ sau vách, mô phỏng: chạm 38 → 13 trên 40 lượt |

CVaR và kế hoạch dự phòng dựa trên các bài đã dẫn trong [JMID_RISK.md](JMID_RISK.md). Transformer, DDIM và energy score là kỹ thuật có sẵn.

**Dự báo chính xác hơn**, ngày validation, sai số trung bình ở 4,8 s: `dual` 330 cm, `near_far` 309 cm, JMID 230 cm.

**Nên nói thẳng khi được hỏi:**

- Dự báo chung cho cả nhóm chỉ hơn dự báo riêng từng người một chút: 87 so với 90 cm. Phần lớn cải thiện đến từ mạng mới và dữ liệu.
- Trên quỹ đạo người thật ghi sẵn, JMID xét rủi ro **không** né từng người tốt hơn Near-Far, và nhường nhầm nhiều hơn.
- Chưa thử với người thật.
