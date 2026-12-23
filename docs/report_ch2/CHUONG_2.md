# CHƯƠNG 2 – Nội dung bổ sung và chỉnh sửa

> **Ghi chú cho người biên tập (xóa trước khi nộp).**
> Nguyên tắc phân chia: **Chương 2 giải thích lý thuyết và lý do chọn phương
> pháp**, không nêu tham số hay kết quả của nhóm. **Chương 5 trình bày cách nhóm
> áp dụng**, kèm tham số, cấu hình và số đo. Mỗi khái niệm ở Chương 5 đều nên có
> phần nền tảng tương ứng ở Chương 2 (bảng đối chiếu ở cuối file).
>
> Tài liệu này gồm:
> - **(A) Sửa** ba đoạn đã viết nhưng chưa khớp với Chương 5: 2.2.2, 2.3.2 và 2.3.3.
> - **(B) Viết mới** các mục đang để trống: 2.3.4 và 2.4.1–2.4.5, cùng một mục
>   gợi ý thêm là 2.4.6.
> - **(C)** Đề nghị đổi tên một số đề mục, ba hình mới và danh sách tài liệu tham khảo cần thêm.
>
> Tài liệu đã có trong báo cáo được giữ số [1]–[15]. Tài liệu mới đánh số từ [T1];
> nhóm đánh số lại khi ghép vào danh mục chung.

---

## (A) Các đoạn cần sửa

### 2.2.2. Odometry, hệ tọa độ TF và hợp nhất cảm biến (thay đoạn hiện tại)

> Lý do sửa: đoạn cũ viết "EKF/UKF là phương án cần đánh giá…, chưa khẳng định".
> Nhánh thực nghiệm đã dùng EKF (`robot_localization`), và Chương 5 mô tả cấu hình này.

Odometry ước lượng chuyển động tương đối của robot bằng cách tích phân vận tốc
bánh xe theo thời gian. Phương pháp này cho kết quả mượt và tần số cao nhưng sai
số tích lũy theo quãng đường, nhất là khi bánh Mecanum trượt. IMU đo trực tiếp
vận tốc góc nên giúp ước lượng hướng quay ổn định hơn, nhưng gia tốc của IMU có
nhiễu và độ lệch. Hợp nhất hai nguồn này cho ước lượng tốt hơn từng nguồn riêng lẻ.

Bộ lọc Kalman mở rộng (EKF) biểu diễn trạng thái robot bằng vectơ $x_k$ và ma
trận hiệp phương sai $P_k$, rồi lặp hai bước:

$$
\text{Dự đoán: } \hat x_{k|k-1} = f(x_{k-1}, u_k),\quad P_{k|k-1} = F_k P_{k-1} F_k^\top + Q_k
$$
$$
\text{Cập nhật: } K_k = P_{k|k-1}H_k^\top (H_k P_{k|k-1} H_k^\top + R_k)^{-1},\quad
x_k = \hat x_{k|k-1} + K_k\big(z_k - h(\hat x_{k|k-1})\big)
$$

trong đó $Q_k$ là nhiễu quá trình, $R_k$ là nhiễu đo, $F_k$ và $H_k$ là Jacobian
của mô hình chuyển động và mô hình đo. Mỗi cảm biến chỉ nên cung cấp những đại
lượng nó đo tin cậy, ví dụ encoder cho vận tốc tịnh tiến và IMU cho vận tốc góc.
Điều kiện tiên quyết là các nguồn có timestamp đồng bộ, đúng quy ước trục và
hiệp phương sai hợp lý.

Hệ tọa độ trong ROS tuân theo REP-103 (+X tiến, +Y trái, +Z lên) và REP-105, với
chuỗi `map → odom → base_link`. Biến đổi `odom → base_link` liên tục nhưng trôi
dần; biến đổi `map → odom` do bộ định vị hiệu chỉnh và có thể nhảy để bù sai số
tích lũy. Các khung cảm biến (LiDAR, camera, IMU) gắn cố định với `base_link`
theo kích thước cơ khí. Vì vậy dữ liệu từ nhiều cảm biến có thể chuyển về cùng
một hệ tọa độ tại đúng thời điểm đo. Cấu hình EKF và cây TF của robot được trình
bày ở mục 5.3.1.

### 2.3.2. SLAM, định vị và bản đồ (bổ sung vào đoạn hiện tại)

Bản đồ lưới chiếm dụng (occupancy grid) chia mặt phẳng thành các ô. Mỗi ô lưu
xác suất bị chiếm, thường dưới dạng log-odds
$l = \log\frac{p}{1-p}$ để cập nhật bằng phép cộng khi có phép đo mới. Ô được
phân loại thành trống, có vật cản hoặc chưa biết.

**SLAM dựa trên đồ thị.** Mỗi tư thế robot là một nút; ràng buộc giữa hai tư thế
có được từ odometry hoặc từ so khớp scan LiDAR (scan matching). Khi robot quay
lại nơi đã qua, phát hiện đóng vòng (loop closure) thêm một ràng buộc giữa hai
nút xa nhau. Bộ tối ưu phi tuyến (ví dụ Ceres) điều chỉnh toàn bộ đồ thị để giảm
sai số tích lũy. `slam_toolbox` [T5] là một hiện thực của cách tiếp cận này trong ROS 2.

**Định vị Monte Carlo (AMCL).** Khi đã có bản đồ, tư thế robot được biểu diễn
bằng tập hạt (particle). Mỗi hạt dịch chuyển theo mô hình chuyển động có nhiễu,
được đánh trọng số theo độ khớp giữa scan LiDAR và bản đồ (mô hình likelihood
field), rồi được lấy mẫu lại [T6]. "Adaptive" nghĩa là số hạt thay đổi theo độ
bất định: nhiều hạt khi chưa chắc vị trí, ít hạt khi đã hội tụ. Với robot
Mecanum cần chọn mô hình chuyển động đa hướng (omni) vì robot có thể dịch ngang.

### 2.3.3. Navigation2, DWB và MPPI (thay đoạn hiện tại)

> Lý do sửa: đoạn cũ nêu "baseline B0 với costmap 10 × 10 m, inflation 0,20 m và
> chân trời dự đoán 4 s". Các số này không khớp với file cấu hình đang chạy
> (costmap cục bộ 3 × 3 m, inflation 0,22 m, chân trời 1,75 s; xem mục 5.2.4).
> Chương 2 không nên nêu tham số; tham số đã có ở Chương 5.

Nav2 [T7] tổ chức điều hướng thành các server độc lập, được điều phối bởi cây
hành vi (behavior tree). **Planner server** tìm đường toàn cục trên costmap toàn
cục, ví dụ bằng Dijkstra hoặc A*. **Controller server** sinh lệnh vận tốc ở tần
số cao để bám đường trong khi tránh vật cản cục bộ. **Behavior server** thực hiện
các hành vi phục hồi như quay tại chỗ hoặc lùi. Costmap gồm nhiều lớp chồng lên
nhau: lớp tĩnh từ bản đồ, lớp vật cản từ cảm biến, lớp voxel 3D, lớp lạm phát
(inflation) tạo vùng đệm quanh vật cản, và bộ lọc vùng cấm (keepout).

**DWB (Dynamic Window Based)** kế thừa phương pháp cửa sổ động [T8]. Ở mỗi chu
kỳ, DWB lấy mẫu các cặp vận tốc nằm trong giới hạn gia tốc của robot (cửa sổ
động). Mỗi cặp vận tốc được mô phỏng thành quỹ đạo ngắn và chấm điểm bằng các
critic (bám đường, hướng tới đích, khoảng cách vật cản). DWB chọn quỹ đạo có
điểm tốt nhất. Phương pháp đơn giản và dễ hiểu, nhưng mỗi quỹ đạo giữ vận tốc
không đổi và chỉ phản ứng với trạng thái vật cản hiện tại.

**MPPI (Model Predictive Path Integral)** [T9] là điều khiển dự báo dựa trên lấy
mẫu. Thuật toán lấy mẫu $B$ chuỗi điều khiển quanh nghiệm tối ưu trước đó và mô
phỏng chúng qua mô hình động học trên chân trời $T$ bước. Mỗi quỹ đạo nhận tổng
chi phí $J_b$ từ các critic. Nghiệm mới là trung bình có trọng số:

$$
u^* = \sum_{b=1}^{B} w_b\,u_b,\qquad
w_b = \frac{\exp(-J_b/\lambda)}{\sum_{b'} \exp(-J_{b'}/\lambda)}
$$

với $\lambda$ là "nhiệt độ" điều chỉnh mức ưu tiên quỹ đạo tốt. Khác với DWB,
chuỗi điều khiển của MPPI thay đổi theo từng bước nên quỹ đạo linh hoạt hơn.
Critic có thể là **hàm bất kỳ của vị trí và thời điểm** trên quỹ đạo, vì vậy có
thể đưa chi phí của **vật cản tại thời điểm tương lai** vào MPPI. Đây là cơ sở
để tích hợp dự báo chuyển động người ở mục 5.2.4. Nav2 cung cấp MPPI với mô hình
`DiffDrive`, `Omni` (phù hợp Mecanum) và `Ackermann`, xử lý song song bằng vector hóa.

---

## (B) Nội dung viết mới

### 2.3.4. Phương pháp tránh vật cản động

Vật cản động như người đi bộ hay xe đẩy thay đổi vị trí trong khoảng thời gian
robot thực hiện kế hoạch. Có hai nhóm phương pháp chính.

**Tránh phản ứng (reactive).** Robot chỉ dùng vị trí hiện tại của vật cản. Trong
Nav2, vật cản được đánh dấu vào costmap và xóa bằng ray tracing khi vùng đó trống
trở lại. Các phương pháp hình học như Velocity Obstacle và ORCA [T10] xét thêm vận
tốc hiện tại để chọn vận tốc không va chạm, với giả định vật cản giữ nguyên vận
tốc. Mô hình lực xã hội (social force) [T11] coi người và robot chịu lực đẩy lẫn
nhau. Nhóm phương pháp này đơn giản nhưng phản ứng muộn: trong hành lang hẹp,
robot thường dừng đột ngột hoặc đi vòng quá gần người, và có thể bị "đóng băng"
trong đám đông [5].

**Tránh dựa trên dự báo (predictive).** Trước hết dự đoán quỹ đạo tương lai của
vật cản, sau đó lập kế hoạch trong không gian–thời gian. Một cách biểu diễn phổ
biến là **costmap có trục thời gian**: mỗi lát thời gian $t_k$ lưu chi phí tại
các vị trí mà vật cản có thể có mặt ở $t_k$. Bộ điều khiển chấm điểm điểm thứ
$k$ của quỹ đạo robot bằng lát thời gian tương ứng. Robot nhờ đó tránh **nơi
người sắp đến** thay vì nơi người đang đứng, và có thể chủ động giảm tốc hoặc
nhường lối sớm [9]. Chất lượng của phương pháp phụ thuộc vào độ chính xác dự
báo [8] và độ trễ của chuỗi xử lý: dự báo quá cũ có thể gây hại hơn không dự báo.

**Lớp bảo vệ độc lập.** Vì cả phát hiện lẫn dự báo đều có thể sai, hệ thống an
toàn tách phần **tối ưu quỹ đạo** khỏi phần **chặn lệnh**. Các thành phần chặn
lệnh gồm bộ giám sát va chạm (collision monitor: dừng hoặc giảm tốc khi footprint
dự kiến chạm vật cản trong thời gian ngắn), kiểm tra mặt sàn và cơ chế chỉ một
nguồn lệnh có quyền điều khiển. Các lớp này không phụ thuộc AI. Chương 5 trình
bày cách nhóm kết hợp tránh dự báo với các lớp bảo vệ này.

**[HÌNH 2.3 – đặt cuối mục]** `figures/H2_03_phan_ung_vs_du_bao.png`

*Hình 2.3. Tránh phản ứng (chỉ dùng vị trí hiện tại) so với tránh dựa trên dự báo.*

### 2.4.1. Bài toán phát hiện người và nhận thức vật cản động

**Phát hiện đối tượng trên ảnh.** Bài toán trả về các hộp bao (bounding box),
lớp và độ tin cậy cho từng đối tượng. Bộ phát hiện một giai đoạn họ YOLO [T1]
dự đoán trực tiếp hộp và lớp trên lưới đặc trưng trong một lần lan truyền, nên
đủ nhanh cho thời gian thực trên thiết bị nhúng. Các phiên bản gần đây như
YOLO26 [T2] không dùng anchor và tối ưu cho thiết bị biên. Đầu ra thô thường
được lọc theo ngưỡng tin cậy và thuật toán triệt tiêu không cực đại (NMS) với
ngưỡng IoU:

$$
\mathrm{IoU}(A,B) = \frac{|A \cap B|}{|A \cup B|}
$$

Mô hình huấn luyện trên COCO [T3] đã có lớp `person`, nên có thể dùng trực tiếp
cho bài toán phát hiện người mà không cần huấn luyện lại.

**Định vị 3D bằng camera RGB-D.** Camera chiều sâu cho giá trị $Z$ tại mỗi điểm
ảnh. Khi ảnh depth đã căn chỉnh theo ảnh màu, điểm ảnh $(u, v)$ có độ sâu $Z$ được chiếu
ngược theo mô hình pinhole với tham số nội $(f_x, f_y, c_x, c_y)$:

$$
X = \frac{(u - c_x)\,Z}{f_x},\qquad Y = \frac{(v - c_y)\,Z}{f_y}
$$

Khó khăn chính là hộp bao chứa cả nền phía sau người, nên độ sâu cần được ước
lượng bền vững, ví dụ bằng median trên vùng thân kết hợp loại ngoại lai.

**Nhận thức từ LiDAR.** Scan 2D được phân cụm theo khoảng cách giữa các điểm
liên tiếp. Cụm có kích thước phù hợp với chân người hoặc vật cản nhỏ được giữ
lại, còn cụm dạng đường thẳng dài được coi là tường. LiDAR đo khoảng cách chính
xác, góc quét rộng và không phụ thuộc ánh sáng, nhưng không phân biệt được người
với vật khác. Camera thì ngược lại. Hai nguồn bổ trợ cho nhau.

**Theo dõi nhiều đối tượng (MOT).** Để biết người di chuyển thế nào, các phát
hiện ở từng khung phải được gán vào cùng một danh tính (ID). Cách làm phổ biến:
bộ lọc Kalman [T12] với mô hình vận tốc không đổi dự đoán vị trí mỗi track; ma
trận chi phí giữa dự đoán và quan sát được giải bằng thuật toán Hungarian [T13]
để có phép gán tối ưu; các cặp quá xa bị loại bằng cổng (gating) theo khoảng
cách Euclid hoặc Mahalanobis. Track mới được tạo cho quan sát không được gán,
track cũ bị xóa khi mất quan sát quá lâu.

### 2.4.2. Kiến trúc mô hình dự đoán chuyển động

> Đề nghị đổi tên: **"Mô hình dự đoán chuyển động người"**. Nếu giữ chữ
> "World Model", dùng đoạn cuối mục này để giải thích phạm vi.

**Phát biểu bài toán.** Cho vị trí của $N$ người trong $T_{obs}$ bước quan sát
$\{p_i^t\}_{t=1}^{T_{obs}}$, dự đoán vị trí trong $T_{pred}$ bước tiếp theo.
Thiết lập chuẩn trong nghiên cứu là $T_{obs} = 8$, $T_{pred} = 12$. Chuyển
động của một người phụ thuộc vào người xung quanh (tránh nhau, đi theo nhóm), nên mô
hình cần học được **tương tác xã hội**.

**Các hướng tiếp cận.**

- *Mô hình vận tốc không đổi*: đơn giản, là baseline bắt buộc khi đánh giá. Mô
  hình này cho kết quả khá tốt trong khoảng dự báo ngắn.
- *Mô hình chuỗi*: Social-LSTM [T14] dùng LSTM cho từng người và lớp "social
  pooling" chia sẻ trạng thái ẩn giữa những người gần nhau. Social-GAN [T15] sinh
  nhiều quỹ đạo khả dĩ bằng mạng đối nghịch.
- *Mô hình đồ thị*: Social-STGCNN [T4] biểu diễn cả cảnh dưới dạng **đồ thị
  không–thời gian**: mỗi người là một nút, cạnh có trọng số theo mức độ gần nhau.
  Mô hình dùng tích chập đồ thị (GCN) [T16] theo không gian, rồi tích chập theo
  trục thời gian (TXP-CNN) để ngoại suy, không cần mạng hồi quy.

**Tích chập đồ thị.** Với ma trận kề $A$ (cộng thêm vòng lặp $I$) và ma trận bậc
$D$, một lớp GCN cập nhật đặc trưng nút:

$$
H^{(l+1)} = \sigma\!\left(D^{-1/2}(A + I)D^{-1/2}\, H^{(l)}\, W^{(l)}\right)
$$

Social-STGCNN đặt trọng số cạnh $a_{ij} = 1/\lVert v_i - v_j\rVert$, tức hai nút
càng gần nhau thì ảnh hưởng lẫn nhau càng mạnh. Đầu ra mỗi bước là tham số phân
phối Gauss hai chiều $(\mu_x, \mu_y, \sigma_x, \sigma_y, \rho)$, nên mô hình cho
cả vị trí kỳ vọng lẫn độ bất định. Mô hình nhỏ (cỡ vài nghìn tham số) và suy
luận rất nhanh. Đây là ưu điểm quan trọng khi triển khai trên Jetson.

**Chỉ số đánh giá.** ADE là sai số dịch chuyển trung bình trên mọi bước dự báo;
FDE là sai số tại bước cuối:

$$
\mathrm{ADE} = \frac{1}{N T_{pred}}\sum_{i}\sum_{t}\lVert \hat p_i^t - p_i^t\rVert,\qquad
\mathrm{FDE} = \frac{1}{N}\sum_i \lVert \hat p_i^{T_{pred}} - p_i^{T_{pred}}\rVert
$$

**Về khái niệm World Model.** World Model [3] là mô hình học được động lực của
môi trường, cho phép tác tử "tưởng tượng" trạng thái tương lai để lập kế hoạch.
Trong đề tài, khái niệm này được hiểu theo nghĩa hẹp: hệ thống chỉ dự báo phần
**động** của môi trường (người) trong khoảng ngắn. Phần **tĩnh** do bản đồ và
costmap đảm nhiệm. Hệ thống không học mô hình động lực toàn cảnh.

### 2.4.3. Học tăng cường, điều khiển dự báo và chiến lược nhường đường

> Đề nghị đổi tên: **"Học tăng cường, điều khiển dự báo và chiến lược nhường
> đường"**. Hệ thống cuối cùng không dùng RL (xem 5.2.4). Mục này trình bày RL
> như hướng nghiên cứu liên quan và giải thích lý do chọn MPPI.

**Học tăng cường (RL).** Bài toán điều hướng được mô hình hóa thành quá trình
quyết định Markov $(S, A, P, R, \gamma)$. Tác tử học chính sách $\pi(a \mid s)$
cực đại hóa tổng phần thưởng chiết khấu $\mathbb{E}\big[\sum_t \gamma^t r_t\big]$.
Phần thưởng thường gồm thưởng khi tới đích và phạt khi va chạm, khi đi quá gần
người hay khi mất thời gian. Các nghiên cứu [10]–[12] cho thấy RL có thể học hành
vi tránh vật cản động phức tạp. RL đòi hỏi nhiều dữ liệu tương tác, thường phải
huấn luyện trong mô phỏng, và chính sách học được khó giải thích, khó chứng minh
an toàn, dễ suy giảm khi chuyển sang robot thật (sim-to-real gap).

**So sánh với điều khiển dự báo lấy mẫu.** MPPI không cần huấn luyện. Hành vi
được định nghĩa tường minh qua các hàm chi phí, có thể kiểm tra và tinh chỉnh
từng thành phần. Mô hình học máy chỉ dùng cho phần cần dữ liệu là dự báo chuyển
động người. Phần quyết định được giữ trong một khung điều khiển có giới hạn vận
tốc, gia tốc và critic vật cản. Cách kết hợp "dự báo học được + tối ưu dựa trên
mô hình" vì vậy phù hợp với một nguyên mẫu cần chạy an toàn trên phần cứng thật
và có thể đánh giá từng khối.

**Chuẩn mực xã hội và nhường đường.** Theo lý thuyết không gian riêng
(proxemics) của Hall [T17], con người duy trì các vùng khoảng cách: vùng thân mật
(< 0,45 m), vùng cá nhân (0,45–1,2 m) và vùng xã hội (1,2–3,6 m). Robot hoạt động
cạnh người nên hạn chế đi vào vùng cá nhân, không cắt ngang ngay trước mặt người
đang di chuyển và nhường lối trong lối đi hẹp [6], [13]. Có hai cách hiện thực:
(1) **luật tường minh**, như máy trạng thái "dừng – chờ – đi tiếp" hoặc ưu tiên
đi bên phải; (2) **hàm chi phí**: đặt chi phí cao tại vùng quanh vị trí dự báo
của người, để bộ tối ưu tự chọn giảm tốc, đi vòng phía sau hoặc dịch ngang. Robot
Mecanum có lợi thế ở cách (2) vì có thể dịch ngang nhường lối mà không phải xoay thân.

### 2.4.4. Dữ liệu, tiền xử lý và các phương pháp đối chứng

**Dữ liệu chuẩn.** Bộ phát hiện người thường được huấn luyện trên COCO [T3],
gồm hơn 200 nghìn ảnh có nhãn và 80 lớp. Bài toán dự báo quỹ đạo thường dùng
ETH [T18] và UCY [T19]. Hai bộ này có 5 cảnh (ETH, Hotel, Univ, Zara1, Zara2)
với tọa độ người theo mét, lấy mẫu 0,4 s. Giao thức đánh giá phổ biến là
*leave-one-out*: huấn luyện trên 4 cảnh, kiểm thử trên cảnh còn lại.

**Tiền xử lý quỹ đạo.** Các bước thường gặp:

- Đưa tọa độ về hệ mét trong một khung cố định.
- Nội suy về bước thời gian đều.
- Dùng độ dịch chuyển tương đối thay cho vị trí tuyệt đối, để mô hình không phụ
  thuộc vị trí cảnh.
- Loại track quá ngắn.

Làm giàu dữ liệu bằng xoay, lật và tỉ lệ quỹ đạo giúp mô hình bất biến với hướng
đi. Khi bước thời gian hoặc đơn vị lúc suy luận khác lúc huấn luyện, phải biến
đổi đầu vào cho khớp, nếu không dự báo sai lệch có hệ thống.

**Rò rỉ dữ liệu.** Với dữ liệu chuỗi thời gian, chia ngẫu nhiên theo khung hình
làm cho các đoạn gần như trùng nhau rơi vào cả tập huấn luyện lẫn tập kiểm thử.
Kết quả kiểm thử khi đó bị đánh giá quá cao. Cần chia theo **cảnh hoặc theo lượt
ghi**. Nguyên tắc tương tự áp dụng cho việc tinh chỉnh tham số hệ thống: dữ liệu
dùng để chỉnh ngưỡng không được dùng lại để báo cáo kết quả.

**Chỉ số và phương pháp đối chứng.**

| Khối | Chỉ số | Đối chứng điển hình |
|---|---|---|
| Phát hiện người | Precision, Recall, mAP@0,5; sai số khoảng cách (m) | Phân cụm hình học từ depth/LiDAR |
| Dự báo quỹ đạo | ADE, FDE (m) | Mô hình vận tốc không đổi |
| Điều hướng | Tỉ lệ tới đích, thời gian, chiều dài đường, khoảng cách nhỏ nhất tới người, số lần dừng khẩn cấp | DWB; MPPI không dự báo; MPPI có dự báo nhưng trọng số 0 |
| Triển khai | Độ trễ (P50/P95), tần số, CPU/GPU/RAM | Suy luận CPU so với GPU |

So sánh công bằng đòi hỏi cùng bản đồ, cùng điểm xuất phát và đích, cùng giới
hạn vận tốc, cùng lớp an toàn và cùng kịch bản người. Chỉ thay đổi đúng thành
phần cần đánh giá.

### 2.4.5. Nhận diện biển phòng học và xác minh đích đến

**Nhận dạng ký tự quang học (OCR) trên ảnh cảnh thực** thường gồm hai giai đoạn:

1. **Phát hiện vùng chữ.** Tìm vị trí các dòng chữ trong ảnh. DBNet [T20] phân
   đoạn ảnh thành bản đồ xác suất "là chữ", kèm một bản đồ ngưỡng học được
   (differentiable binarization). Nhờ vậy mô hình tách được vùng chữ có hình dạng
   bất kỳ với hậu xử lý đơn giản.
2. **Nhận dạng chuỗi ký tự.** Đọc nội dung từng vùng đã cắt. Cách truyền thống là
   CRNN với hàm mất mát CTC. TrOCR [T21] dùng kiến trúc Transformer
   encoder–decoder: encoder là Vision Transformer đọc ảnh, decoder sinh chuỗi
   ký tự tự hồi quy. Mô hình được huấn luyện trước trên dữ liệu lớn nên đọc tốt
   chữ in trên biển.

Một hướng khác là dùng bộ phát hiện đối tượng (ví dụ YOLO) huấn luyện riêng để
khoanh vùng biển phòng, rồi đưa vùng đó vào bộ nhận dạng chữ. Cách này cần tự
thu thập và gán nhãn ảnh biển phòng. Mô hình OCR tổng quát dùng được ngay nhưng
có thể đọc cả chữ không liên quan trong khung hình.

**Xác minh đích.** Kết quả OCR có thể sai một vài ký tự (ví dụ nhầm "1" với
"I", "0" với "O"). Vì vậy việc xác minh nên kết hợp hai nguồn độc lập: (1) **vị trí**
robot trên bản đồ so với tọa độ phòng đã đánh dấu; (2) **chuỗi OCR** so với tên
phòng mong đợi, theo khớp chính xác hoặc khoảng cách chỉnh sửa (Levenshtein)
nhỏ sau khi chuẩn hóa ký tự. Đích chỉ được xác nhận khi hai nguồn thống nhất.
Chạy OCR trên server thay vì trên robot giúp giảm tải cho thiết bị nhúng, đổi
lại phụ thuộc vào kết nối mạng. Khi đó cần cơ chế gửi lại và chống gửi trùng.

**[HÌNH 2.4 – đặt cuối mục]** `figures/H2_04_ocr_hai_giai_doan.png`

*Hình 2.4. OCR hai giai đoạn và xác minh đích bằng vị trí kết hợp chuỗi ký tự.*

### 2.4.6. Tăng tốc suy luận trên thiết bị biên (mục gợi ý thêm)

> Chương 5.3.3 dùng TensorRT, FP16/FP32 và CUDA Graph nhưng Chương 2 chưa có nền
> tảng cho các khái niệm này. Có thể gộp vào cuối 2.4.2 nếu không muốn thêm mục.

Mô hình huấn luyện bằng PyTorch thường được xuất sang định dạng trung gian ONNX,
rồi biên dịch bằng **TensorRT** thành *engine* tối ưu cho đúng GPU đích. Các kỹ
thuật tối ưu chính:

- **Gộp lớp** (layer fusion): ghép tích chập, chuẩn hóa và hàm kích hoạt thành
  một kernel.
- **Chọn kernel nhanh nhất** cho từng lớp (tactic selection).
- **Giảm độ chính xác số** từ FP32 xuống FP16 hoặc INT8. FP16 thường giữ độ
  chính xác gần như nguyên vẹn mà giảm đáng kể thời gian và bộ nhớ.

Engine phụ thuộc phiên bản TensorRT và kiến trúc GPU nên phải build trên chính
thiết bị. **CUDA Graph** ghi lại chuỗi lệnh GPU một lần rồi phát lại, giảm chi phí
CPU khi gửi nhiều kernel nhỏ. Trên Jetson, CPU và GPU dùng chung bộ nhớ nên có
thể dùng bộ nhớ ánh xạ (mapped/pinned) để giảm sao chép dữ liệu. Khi đánh giá,
cần phân biệt độ trễ riêng của mô hình với độ trễ đầu–cuối và tổng tải hệ thống.

---

## (C) Đổi tên đề mục, hình và tài liệu tham khảo

### Đề xuất đổi tên đề mục (để khớp Chương 5)

| Hiện tại | Đề xuất |
|---|---|
| 2.4.2. Kiến trúc mô hình dự đoán chuyển động / World Model | 2.4.2. Mô hình dự đoán chuyển động người |
| 2.4.3. Phương pháp học tăng cường và chiến lược nhường đường | 2.4.3. Học tăng cường, điều khiển dự báo và chiến lược nhường đường |
| (chưa có) | 2.4.6. Tăng tốc suy luận trên thiết bị biên |

Mục 2.3.3 giữ DWB vì Chương 1 và Chương 7 (7.2.2) có so sánh DWB/MPPI trên nhánh
mô phỏng. Nếu nhóm không có số liệu DWB, nên bỏ DWB khỏi tiêu đề 7.2.2.

### Hình mới

Sinh bằng `python3 docs/report_ch2/make_figures_ch2.py`, ảnh lưu ở
`docs/report_ch2/figures/`:

| Hình | File | Vị trí |
|---|---|---|
| 2.2 | `H2_02_kien_truc_nav2.png` | Cuối mục 2.3.3 |
| 2.3 | `H2_03_phan_ung_vs_du_bao.png` | Cuối mục 2.3.4 |
| 2.4 | `H2_04_ocr_hai_giai_doan.png` | Cuối mục 2.4.5 |

### Bảng đối chiếu Chương 2 ↔ Chương 5

| Chương 2 (lý thuyết) | Chương 5 (áp dụng) |
|---|---|
| 2.2.2 EKF, TF | 5.3.1 EKF bánh xe + IMU, cây TF |
| 2.3.2 SLAM đồ thị, AMCL | 5.3.1 slam_toolbox, AMCL Omni, bản đồ hành lang |
| 2.3.3 Nav2, DWB, MPPI | 5.2.4 tham số MPPI, critic; 5.3.2 cấu hình đối chứng |
| 2.3.4 Tránh phản ứng / dự báo, lớp bảo vệ | 5.2.5 chi phí social + chuỗi lệnh an toàn |
| 2.4.1 YOLO, pinhole, Kalman + Hungarian | 5.2.2 YOLO26n, ROI depth; 5.2.3 tracker |
| 2.4.2 Social-STGCNN, GCN, ADE/FDE | 5.2.3 lưới chi phí theo thời gian |
| 2.4.3 RL, MPPI, proxemics | 5.2.4 SocialGridCritic; 5.2.5 nhường đường |
| 2.4.4 Dữ liệu, rò rỉ, chỉ số | 5.1.2, 5.1.3; Bảng 5.9 |
| 2.4.5 DBNet + TrOCR, xác minh | 5.2.6 goal snapshot, `expected_room` |
| 2.4.6 TensorRT, FP16, CUDA Graph | 5.3.3 triển khai Jetson |

### Tài liệu tham khảo cần thêm

- [T1] J. Redmon, S. Divvala, R. Girshick, A. Farhadi, "You Only Look Once: Unified, Real-Time Object Detection", CVPR 2016.
- [T2] Ultralytics, "YOLO26 – Documentation", https://docs.ultralytics.com (truy cập 12/2026).
- [T3] T.-Y. Lin và cộng sự, "Microsoft COCO: Common Objects in Context", ECCV 2014.
- [T4] A. Mohamed, K. Qian, M. Elhoseiny, C. Claudel, "Social-STGCNN: A Social Spatio-Temporal Graph Convolutional Neural Network for Human Trajectory Prediction", CVPR 2020.
- [T5] S. Macenski, I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world", Journal of Open Source Software, 6(61), 2021.
- [T6] S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005.
- [T7] S. Macenski, F. Martín, R. White, J. Ginés Clavero, "The Marathon 2: A Navigation System", IROS 2020.
- [T8] D. Fox, W. Burgard, S. Thrun, "The Dynamic Window Approach to Collision Avoidance", IEEE Robotics & Automation Magazine, 1997.
- [T9] G. Williams và cộng sự, "Information Theoretic MPC for Model-Based Reinforcement Learning", ICRA 2017.
- [T10] J. van den Berg, S. J. Guy, M. Lin, D. Manocha, "Reciprocal n-Body Collision Avoidance", Robotics Research (ISRR), Springer, 2011.
- [T11] D. Helbing, P. Molnár, "Social force model for pedestrian dynamics", Physical Review E, 51(5), 1995.
- [T12] R. E. Kalman, "A New Approach to Linear Filtering and Prediction Problems", Journal of Basic Engineering, 1960.
- [T13] H. W. Kuhn, "The Hungarian Method for the Assignment Problem", Naval Research Logistics Quarterly, 1955.
- [T14] A. Alahi và cộng sự, "Social LSTM: Human Trajectory Prediction in Crowded Spaces", CVPR 2016.
- [T15] A. Gupta và cộng sự, "Social GAN: Socially Acceptable Trajectories with Generative Adversarial Networks", CVPR 2018.
- [T16] T. N. Kipf, M. Welling, "Semi-Supervised Classification with Graph Convolutional Networks", ICLR 2017.
- [T17] E. T. Hall, *The Hidden Dimension*, Doubleday, 1966.
- [T18] S. Pellegrini, A. Ess, K. Schindler, L. Van Gool, "You'll Never Walk Alone: Modeling Social Behavior for Multi-target Tracking", ICCV 2009.
- [T19] A. Lerner, Y. Chrysanthou, D. Lischinski, "Crowds by Example", Computer Graphics Forum, 2007.
- [T20] M. Liao, Z. Wan, C. Yao, K. Chen, X. Bai, "Real-time Scene Text Detection with Differentiable Binarization", AAAI 2020.
- [T21] M. Li và cộng sự, "TrOCR: Transformer-based Optical Character Recognition with Pre-trained Models", AAAI 2023.
