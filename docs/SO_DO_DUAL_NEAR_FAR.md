# Sơ đồ và công thức của `dual` và Near-Far

Cùng kiểu với [SO_DO_JMID.md](SO_DO_JMID.md). Mỗi hình có bản PNG và SVG trong [so_do_dual_near_far/](so_do_dual_near_far/), khổ 16:9.
Mọi con số lấy từ mã và tệp mạng ở nhánh này. **Kết quả chỉ từ mô phỏng và dữ liệu ghi sẵn, chưa có người thật.**

Một câu: cả hai dùng cùng một kiểu mạng đồ thị nhỏ và cùng bộ né. Near-Far thay mạng xa bằng bản train lại, và tách xung đột gần với xa.

## 1. `dual`

![Pipeline của dual](so_do_dual_near_far/1-dual-pipeline.png)

## 2. Near-Far

![Pipeline của Near-Far](so_do_dual_near_far/2-near-far-pipeline.png)

## 3. Khác nhau ở đâu

![dual và Near-Far](so_do_dual_near_far/4-dual-va-near-far.png)

| | `dual` | Near-Far |
|---|---|---|
| Mạng gần, tới 1,2 s | Full52 | Full52, y hệt |
| Mạng xa, 1,2 đến 4,8 s | Trọng số ETH của tác giả | FAR, train lại trên THÖR-MAGNI và ETH/UCY |
| Tin mạng xa bao nhiêu | 14 đến 40 % khi đi thẳng, 23 đến 42 % khi rẽ | 100 % |
| Bắt đầu né | Từ 20 %, mọi lúc trong 3,5 s tới | Từ 40 %. Sau 1,5 s phải kéo dài 0,3 s và chỉ được giảm còn 50 % tốc độ |
| Cách né đủ tốt khi | Xác suất dưới 15 % | Dưới 25 % |
| Mức phạt khi gần người | 2 | 12 |
| LiDAR thêm người ngoài vùng camera | Không | Có |
| Nhớ người bị che khuất | Không | 2,5 s |

## 4. Mạng Social-STGCNN

![Mạng Social-STGCNN](so_do_dual_near_far/3-mang-social-stgcnn.png)

**Đồ thị.** $\mathbf v_i$ là bước đi của người $i$ trong một bước thời gian. Mỗi bước có một ma trận:

```math
a_{ij}=\frac{1}{\lVert\mathbf v_i-\mathbf v_j\rVert}\ (i\ne j),\quad a_{ii}=1,\qquad \mathbf L=\mathbf I-\mathbf D^{-1/2}\mathbf A\,\mathbf D^{-1/2}
```

Hai người đi giống hệt nhau thì $a_{ij}=0$. **Mạng chỉ biết hai người đi giống nhau cỡ nào, không biết họ đứng cách nhau bao xa.**
JMID thì có vị trí và khoảng cách giữa từng cặp người.

**Đầu ra** là một phân phối chuẩn hai chiều cho mỗi bước, cộng dồn thành đường đi:

```math
\boldsymbol\mu(t)=\sum_{k\le t}(\mu_x,\mu_y)_k,\qquad
\boldsymbol\Sigma(t)=\sum_{k\le t}\begin{pmatrix}\sigma_x^2&\rho\sigma_x\sigma_y\\\rho\sigma_x\sigma_y&\sigma_y^2\end{pmatrix}_k,\qquad \sigma=e^{s},\ \rho=\tanh r
```

| Khối | ETH và FAR | Full52 |
|---|---|---|
| Tích chập đồ thị | 15 | 120 |
| Nhánh tắt | 25 | 25 |
| Tích chập thời gian | 101 | 101 |
| 8 bước thành 12 bước, 4 lớp | 4.805 | 4.805 |
| Lớp ra | 1.308 | 1.308 |
| **Tổng đang dùng** | **6.254** | **6.359** |

Bài báo ghi 7.563 vì mã của tác giả khai báo thêm một lớp 1.309 tham số nhưng không chạy tới.

## 5. Nối hai dự báo

$\mathbf f(t)$ là mạng xa, $\mathbf v$ là vận tốc hiện tại, $w(t)$ là mức tin mạng xa ở bảng trên:

```math
\hat{\mathbf y}(t)=\begin{cases}\mathbf g(t)&t\le1{,}2\text{ s (Full52)}\\ \mathbf g(1{,}2)+\mathbf a(t)-\mathbf a(1{,}2)&t>1{,}2\text{ s}\end{cases}
\qquad \mathbf a(t)=w(t)\,\mathbf f(t)+(1-w(t))\,\mathbf v\,t
```

Vùng sai số nối cùng cách, rồi nhân hệ số để 80 % vị trí thật nằm trong elip 80 %. Hệ số của `dual` là 3,0 đến 9,5, của Near-Far 1,1 đến 13,4.
Người gần như đứng yên (dưới 8 cm trong 0,7 s) thì giữ nguyên chỗ, chỉ cho vùng sai số lớn dần.

## 6. Khi nào né

Xác suất robot lọt vào vùng 0,65 m quanh một người, $d$ là khoảng cách, $\sigma_n,\sigma_t$ là sai số dọc và ngang hướng tới người đó:

```math
P=\max_{\text{người},\,t\le3{,}5}\left[\Phi\!\Big(\tfrac{0{,}65-d}{\sigma_n}\Big)-\Phi\!\Big(\tfrac{-0{,}65-d}{\sigma_n}\Big)\right]\operatorname{erf}\!\Big(\tfrac{0{,}65}{\sqrt2\,\sigma_t}\Big)
```

- Người cắt ngang: ưu tiên chậm lại. Người đi tới hoặc đứng chắn: ưu tiên lệch sang bên người đó không đi.
- Robot thử lệch 0,3, 0,5 rồi 0,8 m, bỏ lối có vật cản, lấy cách đầu tiên có xác suất đủ thấp. Đường nào cũng qua MPPI và lớp an toàn.
- `jmid` dùng cùng bộ né này, nhưng $P$ là tỉ lệ trong 20 kịch bản mà robot gặp bất kỳ ai.

## 7. Bản nào tốt nhất theo số liệu

**`jmid`.** Dự báo cả nhóm tốt nhất trên cả hai tập, số lần chạm ngang Near-Far và ít hơn hẳn `dual`.

**Dự báo**, sai số trung bình / sau 4,8 giây, mét, thấp là tốt. `jmid_risk` dùng đúng dự báo của `jmid`.

| | Đi thẳng đều | `dual` | Near-Far | `jmid` |
|---|---|---|---|---|
| [ETH](DO_TREN_ETH.md), từng người (ADE / FDE) | 0,68 / 1,35 | **0,60 / 1,20** | 0,68 / 1,46 | **0,60** / 1,30 |
| [ETH](DO_TREN_ETH.md), cả nhóm (JADE / JFDE) | 0,75 / 1,42 | 0,58 / 1,16 | 0,85 / 1,75 | **0,46 / 0,88** |
| [THÖR-MAGNI](DO_TREN_THOR_MAGNI.md), từng người (ADE / FDE) | 1,37 / 3,08 | 1,27 / 2,85 | 1,24 / 2,73 | **0,90 / 1,88** |
| [THÖR-MAGNI](DO_TREN_THOR_MAGNI.md), cả nhóm (JADE / JFDE) | 1,30 / 2,86 | 1,15 / 2,51 | 1,25 / 2,60 | **0,81 / 1,58** |

**Lái**, mô phỏng, số chuyến robot chạm người:

| | Không AI | `dual` | Near-Far | `jmid` | `jmid_risk` |
|---|---|---|---|---|---|
| [ETH](DO_TREN_ETH.md), 98 chuyến | 54 | 41 | 33 | **30** | 38 |
| [THÖR-MAGNI](DO_TREN_THOR_MAGNI.md), 134 chuyến | 90 | 79 | **65** | 69 | 73 |
| Cộng lại, 232 chuyến | 144 (62 %) | 120 (52 %) | **98 (42 %)** | **99 (43 %)** | 111 (48 %) |
| Tới đích không va chạm, 232 chuyến | 38 % | 48 % | **58 %** | **57 %** | 52 % |
| [Người bước ra từ góc khuất](BAO_CAO_MAT_DAU.md), 40 lượt | 37 | chưa đo | 37 | 23 | **13** |

- Trên ETH, dự báo từng người của `jmid` không hơn `dual`: ADE bằng nhau, FDE của `dual` thấp hơn 0,10 m. `jmid` hơn khi tính cả nhóm.
- `jmid` trừ Near-Far: +0,4 điểm % số chuyến chạm người (−4,9 đến +5,7), coi như ngang nhau.
- `jmid` trừ `dual`: −9,1 điểm (−14,5 đến −3,1). `jmid` trừ `jmid_risk`: −5,2 điểm (−10,7 đến +0,5), chưa chắc chắn.
- `jmid_risk` chỉ hơn ở góc khuất. Near-Far nhường nhầm ít hơn `jmid`: 22 so với 35 % ([JMID_RISK.md](JMID_RISK.md)).
- Khoảng tin cậy 95 % tính bằng bootstrap theo cặp, gom theo từng phút ghi hình. Người trong bản ghi không né robot, nên tỉ lệ chạm chỉ để so các bản với nhau.
