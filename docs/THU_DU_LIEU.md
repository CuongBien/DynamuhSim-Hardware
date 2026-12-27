# Thu dữ liệu người đi bộ trên Jetson

Dữ liệu này dùng để so sánh các model dự báo và chỉnh tham số. Công cụ nằm trong
[tools/dataset](../ros2/mecanum_social_grid/tools/dataset). Chúng chỉ nghe topic và không gửi lệnh nào.

**Robot đứng yên, motor tắt trong mọi lượt.** Bộ ghi báo lỗi nếu robot dịch quá 3 cm, xoay quá 1,5° hoặc
`/cmd_vel` có lệnh khác 0.

## 1. Chuẩn bị một lần

### Chia người vào ba tập trước khi thu

Đặt mã `P01`, `P02`… cho từng người. Giữ bảng tên và mã trên giấy, không để cùng dữ liệu. Tạo file sau
trước buổi đầu tiên và không sửa nữa:

```bash
mkdir -p ~/dynamuhsim_data && printf 'train: [P01, P02]\nval: [P03]\ntest: [P04, P05]\n' > ~/dynamuhsim_data/chia_tap.yaml
```

Mỗi người chỉ thuộc một tập, và mỗi buổi chỉ có người của một tập. Bộ ghi từ chối lượt nào vi phạm.

| Số người | Cách chia | Hạn chế |
|---|---|---|
| 5 (nên dùng) | 2 train, 1 val, 2 test | Tập val không có tình huống hai người |
| 4 | 1 train, 1 val, 2 test | Chỉ tập test có tình huống hai người |
| 3 | 1 train, 1 val, 1 test | Không thể thu tình huống hai người mà không rò dữ liệu |

Muốn cả ba tập đều có tình huống hai người thì cần 6 người.

### Số lượt

Với 5 người và 4 lượt mỗi người, bảy tình huống một người có 20 lượt mỗi loại: 8 train, 4 val, 8 test.
Hai người cắt nhau: 5 lượt train và 5 lượt test. Tổng là 150 lượt. Mức tối thiểu 10 lượt mỗi loại ứng với
2 lượt mỗi người, khi đó tập test chỉ có 4 lượt mỗi loại nên kết quả kém chắc chắn. Muốn quyết định có cần huấn luyện lại model
hay không thì cần ít nhất 15 lượt rẽ (`re_vao` và `re_ra`) ngoài tập test: với 5 người là từ 3 lượt mỗi người, 2 lượt chỉ được 12.

Chia người train thành ít nhất hai buổi ở hai nơi hoặc hai điều kiện sáng khác nhau.

| Buổi | Người | Tập |
|---|---|---|
| S01, S02 | P01, P02 | train |
| S03 | P03 | val |
| S04 | P04, P05 | test |

### Riêng tư

- Hỏi ý kiến từng người trước khi thu và cho họ rút lại.
- Bag không chứa ảnh. `check.py` báo lỗi nếu bag có topic hình ảnh.
- Camera trần quay thẳng xuống đỉnh mũ. Camera quay vạch đo chỉ quay từ đầu gối trở xuống.
- Xóa video sau khi đã có `reference.csv` và kiểm tra xong. Không đưa video vào thư mục dữ liệu.
- Không ghi tên người trong `--note`.

## 2. Chuẩn bị sàn cho mỗi buổi

Chọn khoảng trống ít nhất 6 × 4 m. Dán gốc tọa độ, trục x là hướng trước mặt robot, trục y sang trái.
Đặt robot ở gần gốc và dán băng quanh bánh để thấy ngay nếu nó bị dời.

Tọa độ sàn ghi trong `~/dynamuhsim_data/S01/san.yaml`, đơn vị mét:

```yaml
# Vị trí robot: 4 cọc tròn cao trên 0,3 m, cách tường và cách nhau ít nhất 0,5 m, không thẳng hàng
poles: [[1.5, -1.0], [3.0, 1.2], [4.0, -0.8], [2.0, 1.5]]
pole_radius_m: 0.05
robot_guess: [0.0, 0.0, 0]        # x, y, góc (độ), chỉ cần đúng trong khoảng 0,1 m và 3°

# Chỉ dùng cho camera trần
floor_markers: {10: [1.0, -1.5], 11: [4.0, -1.5], 12: [4.0, 1.5], 13: [1.0, 1.5]}
check_markers:
  20: {xy: [2.5, 0.8], height_m: 0}
  21: {xy: [3.0, -0.8], height_m: 1.5}   # mã trên đỉnh một cây cọc
camera_xy: [2.5, 0.0]             # điểm sàn ngay dưới ống kính, tìm bằng dây dọi
camera_height_m: 2.8
people:
  P01: {marker: 1, height_m: 1.72}       # độ cao của mã trên mũ khi đứng thẳng

# Chỉ dùng cho vạch đo
marks: {A1: [3.0, -1.5], A2: [3.0, -1.0], A3: [3.0, -0.5]}
```

## 3. Bật robot với motor tắt

Trong thư mục repo đang chạy trên Jetson:

```bash
bash start_social_demo.sh social_mode:=mppi social_source:=fused rviz:=false map:=$HOME/maps/TEN_BAN_DO.yaml
```

Không thêm `--navigate`, vì tùy chọn đó bật motor. Không gửi goal. Ở terminal thứ hai, vào cùng thư mục
repo rồi source workspace đã build từ repo đó.

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

```bash
source /opt/ros/jazzy/setup.bash && source "${DYNAMUHSIM_WS:-$HOME/dynamuhsim_ros2_ws}/install/local_setup.bash"
```

```bash
cd ros2/mecanum_social_grid/tools/dataset
```

## 4. Đo vị trí robot trên sàn

Đặt các cọc như trong `san.yaml`, mọi người ra khỏi vùng đo, rồi ghi một lượt:

```bash
python3 record.py hieu_chuan --session S01 --seconds 5
```

```bash
python3 reference.py pose ~/dynamuhsim_data/S01/S01_hieu_chuan_khong-nguoi_01
```

Lệnh thứ hai chỉ dùng `/scan` thô, tìm vị trí robot khớp nhất với các cọc rồi ghi `session.json`. Nó báo
lỗi nếu có cọc lệch quá 5 cm. Cất cọc trước khi cho người đi.

Cuối buổi, đặt lại cọc, ghi thêm một lượt `hieu_chuan` rồi chạy `pose` cho lượt đó. Lệnh báo robot đã dịch
và xoay bao nhiêu so với đầu buổi, và giữ nguyên `session.json`.

## 5. Ghi từng tình huống

```bash
python3 record.py cat_ngang --people P01 --session S01 --runs 4
```

Mỗi lượt, bộ ghi làm bốn việc:

1. Nghe 12 topic trong 3 giây: có dữ liệu, tần số, tuổi phép đo, hai node cùng phát, robot có đứng yên.
   Kiểm tra ổ đĩa đủ chỗ và code đang cài có đúng là code của repo này.
2. Chờ Enter, đếm ngược 3 giây, in `ĐANG GHI`. Người đi bắt đầu lúc này.
3. Ghi MCAP trong 20 giây (đổi bằng `--seconds`). Ctrl+C bỏ lượt đang ghi.
4. Kiểm tra bag ngay và in `ĐẠT` hoặc `KHÔNG ĐẠT`. Lượt không đạt vẫn giữ lại nhưng không vào manifest,
   nên chạy lại lệnh để ghi bù.

Ba topic thường im lặng khi robot đứng yên và không bị tính là lỗi: `/odom` (chỉ có khi chạy odometry
LiDAR), `/social/decision` (chỉ có khi Nav2 đang theo goal), `/cmd_vel` (trong stack này là lệnh lái tay).

> **Không ghi `/dynamuhsim/cmd_vel`.** CommandOwner coi mọi node nghe topic này là ESP32. Một bộ ghi nghe
> topic đó sẽ làm hỏng bước kiểm tra kết nối trước khi cấp quyền motor.

`run.json` lưu commit, nhánh, file sửa chưa commit, máy, cấu hình dự báo, dung lượng đĩa và kết quả kiểm
tra trước. `code.diff` lưu phần code chưa commit. File chưa vào git chỉ được ghi tên, nên hãy commit trước
khi thu.

### Tám tình huống

"Tuyến robot" là đường thẳng trước mặt robot (trục x), dù robot không chạy. Đi tốc độ tự nhiên, không nhìn
vạch. Trong mỗi loại, đổi bên trái và phải, và đổi tốc độ chậm, vừa, nhanh. Mỗi lượt cần ít nhất 2 giây đi
trước sự kiện và 5 giây sau đó. Người đứng yên hoặc ở ngoài vùng đo trước khi thấy `ĐANG GHI`.

| Mã | Cách đi | Thay đổi giữa các lượt |
|---|---|---|
| `doi_dau` | Từ x = 6 m đi thẳng về phía robot, tới cách robot 1 m thì tránh sang một bên | Bên tránh; lệch tuyến 0 hoặc 0,3 m |
| `cat_ngang` | Đi vuông góc qua tuyến robot, từ y = 2 m sang y = −2 m | Cắt tại x = 1,5; 2,5; 3,5 m; hai chiều |
| `re_vao` | Đi song song tuyến robot, cách 1,2 m, rồi rẽ 90° cắt vào tuyến | Bên; điểm rẽ x = 2 hoặc 3 m |
| `re_ra` | Đi trên tuyến về phía robot, tại x = 3 m rẽ 90° ra xa | Bên; góc 45° hoặc 90° |
| `dung_giua_duong` | Đi vào tuyến, dừng hẳn 4 giây tại x = 2,5 m, rồi đi tiếp | Đi tiếp cùng hướng hoặc quay lại; dừng từ từ hoặc đột ngột |
| `che_khuat` | Đi ngang phía sau một tấm chắn cao kín người, rộng khoảng 1 m, đặt tại x = 2 m | Hiện ra rồi đi thẳng hoặc rẽ về tuyến |
| `hai_nguoi_cat_nhau` | Hai người đi ngược chiều và cắt nhau trên tuyến robot | Cách nhau 0,5 hoặc 1 m khi qua; vuông góc hoặc ngược chiều |
| `loi_hep` | Đi về phía robot trong lối rộng 1,2 đến 1,5 m (hai dãy bàn hoặc hành lang) | Lại gần hoặc đi ra xa; sát trái hoặc sát phải |

Với `hai_nguoi_cat_nhau`:

```bash
python3 record.py hai_nguoi_cat_nhau --people P01 P02 --session S01 --runs 5
```

Với `che_khuat`, camera trần phải thấy người cả khi tấm chắn che mất họ khỏi robot. Lượt mà robot không
thấy người vẫn được giữ và chỉ có lưu ý. Bỏ những lượt đó sẽ làm mọi model trông tốt hơn thực tế.

## 6. Kiểm tra lại bag

`record.py` đã kiểm tra từng lượt. Chạy lại cho cả buổi:

```bash
python3 check.py ~/dynamuhsim_data/S01
```

| Topic | Tần số tối thiểu | Khoảng trống tối đa | Tuổi P95 tối đa |
|---|---|---|---|
| `/tf` (odom → base_footprint), `/odometry/filtered` | 30 Hz | 0,2 s | 0,2 s |
| `/scan` | 7 Hz | 0,4 s | 0,3 s |
| `/perception/human_detections` | 8 Hz | 0,4 s | 0,4 s |
| `/perception/tracked_objects`, `/perception/fused_objects` | 7 Hz | 0,4 s | 0,4 s |
| `/social/tracks`, `/social/grid` | 5 Hz | 0,4 s | 0,4 s |

Các ngưỡng này đặt theo tần số danh định và giới hạn 0,5 giây mà tracker bỏ lịch sử. Ghi thử trên Jetson ngày
27/12/2026 (30 giây, camera, LiDAR, YOLO thật, không có người, odometry giả đứng yên) cho: LiDAR 10,0 Hz, YOLO 13,4 Hz,
fusion 23,4 Hz, lưới 11,7 Hz, tuổi P95 từ 0,07 đến 0,14 giây. `/tf` và `/odometry/filtered` **chưa đo với ESP32 thật**. Nếu phải sửa
`TOPICS` trong [common.py](../ros2/mecanum_social_grid/tools/dataset/common.py) thì chạy lại `check.py` cho mọi buổi, trước khi
chốt manifest.

Kiểu message của `/social/grid` và `/social/decision` khác nhau giữa các nhánh. Hãy chạy `check.py` với
workspace đã dùng để ghi.

## 7. Vị trí chuẩn

Không dùng `/perception/*` hay `/social/*` làm chuẩn, vì đó chính là thứ cần đánh giá. `reference.py` không
đọc các topic này.

| | Camera trần (nên dùng) | Vạch đo |
|---|---|---|
| Thiết bị | Camera hoặc điện thoại gắn trần, mã ArUco trên mũ | Băng dính, điện thoại đặt thấp quay chân |
| Kết quả | Liên tục theo khung hình | Chỉ giữa các vạch |
| Phù hợp | Cả 8 tình huống | Đi thẳng, dừng. Rẽ cần vạch dày |
| Công sau khi thu | Tự động | Ghi tay từng lần giẫm vạch |

### Đồng bộ thời gian

Video và Jetson có đồng hồ khác nhau. `reference.py clock` hiện hai mã đổi liên tục theo đồng hồ hệ thống.
Camera quay màn hình đó, và script khớp một đường thẳng giữa thời gian video với thời gian robot. Cách này
sửa cả độ lệch lẫn độ trôi.

1. Hiện đồng hồ trên màn hình nối thẳng vào Jetson nếu có thể:

   ```bash
   python3 reference.py clock
   ```

   Nếu phải dùng laptop, đồng bộ laptop với Jetson bằng chrony trước. `chronyc tracking` phải báo lệch dưới 5 ms.
2. Để màn hình trong khung hình suốt video. Nếu không được, quay ít nhất 5 giây ở đầu và ở cuối video.
3. Quay 60 khung/giây, tốc độ khung cố định, khóa nét và phơi sáng. Một video có thể chứa nhiều lượt liên tiếp.

### Camera trần

1. In mã, cạnh phần đen ít nhất 15 cm, giữ nguyên viền trắng. Mã 10 trở lên cho sàn, mã nhỏ cho mũ:

   ```bash
   python3 reference.py marker 1 --output ~/ma_01.png
   ```

2. Dán các mã sàn, đo tâm bằng thước. Mã kiểm tra không tham gia phép khớp. Ít nhất một mã kiểm tra phải ở
   trên cao, vì sai độ cao camera chỉ lộ ra ở đó. Quay mã này vài giây ở đầu video rồi cất cọc đi, để nó
   không cản người và không thành vật cản với LiDAR.
3. Sau khi thu:

   ```bash
   python3 reference.py ceiling ~/video/s01_1.mp4 ~/dynamuhsim_data/S01/S01_cat_ngang_P01_*
   ```

Mã trên mũ cao hơn sàn nên hình chiếu bị lệch ra xa camera. Script sửa lệch này từ `camera_xy`,
`camera_height_m` và `height_m`. Ống kính góc rộng cần thêm `lens: {matrix: ..., distortion: ...}` từ bước
hiệu chuẩn camera của OpenCV.

### Vạch đo

1. Dán vạch cách nhau 0,5 m dọc đường đi, 0,25 m ở chỗ rẽ và chỗ dừng.
2. Mở video bằng trình phát hiện phần nghìn giây. Ghi thời điểm giữa bàn chân nằm trên vạch vào CSV. Dừng
   trên một vạch thì ghi hai dòng, lúc đến và lúc đi:

   ```text
   person,mark,video_s
   P01,A1,12.433
   P01,A2,12.850
   ```

3. Tính vị trí:

   ```bash
   python3 reference.py marks ~/video/s01_1.mp4 su_kien.csv ~/dynamuhsim_data/S01/S01_cat_ngang_P01_01
   ```

Script nối thẳng hai vạch liên tiếp cách nhau dưới 1,5 giây và không ngoại suy.

### Ước lượng sai số

`reference.csv` có `stamp_ns, person, floor_x, floor_y, x, y, std_m`, với `x, y` trong odom. `std_m` là sai số
1σ của từng điểm, gộp theo căn tổng bình phương. `reference.json` ghi từng phần.

| Nguồn | Lấy từ đâu |
|---|---|
| Phép chiếu camera | Đo: RMS tại các mã kiểm tra |
| Vị trí và góc robot | Đo: độ lệch còn lại ở các cọc. Sai góc 1° gây 7 cm ở 4 m |
| Đồng bộ × tốc độ đi | Đo phần khớp đồng hồ, cộng 20 ms **giả định** cho màn hình và phơi sáng |
| Mã trên mũ hoặc bàn chân so với giữa thân | **Giả định** 5 cm |
| Đọc thời điểm giẫm vạch | **Giả định** 5 cm |

Kiểm tra các con số giả định một lần trong buổi thử:

- **Thân người:** cho một người đứng yên trên một điểm đã đo trong 10 giây, quay ở bốn hướng, rồi so
  `floor_x, floor_y` với điểm đó.
- **Độ trễ:** cho một người đi qua lại trên cùng một đường thẳng. Nếu vị trí chuẩn lệch theo chiều đi, độ trễ
  bằng nửa độ lệch giữa hai chiều chia cho tốc độ.
- **Vạch đo:** cho hai người đọc độc lập cùng một video rồi so kết quả.

Sửa hằng số ở đầu `reference.py` theo kết quả đo. Chênh lệch giữa hai model nhỏ hơn sai số của vị trí chuẩn
thì không kết luận được model nào tốt hơn.

## 8. Chốt manifest

Xem đã đủ lượt chưa:

```bash
python3 manifest.py status
```

Chốt danh sách. File được đặt chỉ đọc và không bao giờ bị ghi đè:

```bash
python3 manifest.py create v1
```

Manifest lưu tập, buổi, tình huống, mã người, commit và SHA-256 của bag, `run.json` và `reference.csv`. Lượt
bị loại được liệt kê kèm lý do. Lệnh từ chối nếu một buổi có người của hai tập, tình huống nào dưới 10 lượt,
một tập thiếu tình huống, hoặc có lượt chưa có vị trí chuẩn. Với 5 người, tập val luôn thiếu tình huống hai
người, nên cần thêm `--allow-incomplete`. Phần thiếu được ghi trong manifest.

Trước mỗi lần đánh giá, kiểm tra dữ liệu còn nguyên:

```bash
python3 manifest.py verify v1
```

Chỉnh tham số trên `train` và `val`. Chỉ chấm `test` một lần, sau khi đã chốt mọi lựa chọn. Thu thêm dữ liệu
thì tạo `v2`, không sửa `v1`.

Lệnh so sánh các model trên manifest này nằm ở [DANH_GIA_ABLATION.md](DANH_GIA_ABLATION.md).

## Danh sách kiểm tra cho buổi thu

- [ ] Code đã commit và đã build bằng `setup_social.sh`
- [ ] `chia_tap.yaml` có mọi người, buổi này chỉ gồm người của một tập
- [ ] Motor tắt, không có `--navigate`, không gửi goal
- [ ] `san.yaml` đã đo, `hieu_chuan` đạt, cọc đã cất
- [ ] Đồng hồ nằm trong khung hình camera
- [ ] Mỗi lượt in `ĐẠT`, lượt hỏng đã ghi bù
- [ ] Ghi lại `hieu_chuan` cuối buổi
- [ ] Đã có `reference.csv` rồi mới xóa video
