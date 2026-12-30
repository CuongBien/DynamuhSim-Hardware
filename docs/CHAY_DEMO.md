# Chạy demo: ba phương pháp, ba thư mục

Mỗi phương pháp có thư mục, nhánh và workspace riêng. Các nhánh chỉ khác nhau **một chữ** trong
`ros2/dynamuhsim_navigation/config/social_profile.txt`, nên sửa lỗi chung ở một nhánh rồi gộp sang nhánh khác không đụng nhau.

| Phương pháp | Thư mục robot | Thư mục web | Nhánh (cả hai repo) | Workspace |
|---|---|---|---|---|
| **`jmid`, nên dùng cho demo** | `~/DynamuhSim-Hardware-demo-jmid` | `~/DynamuhSim-Website-demo-jmid` | `feat/demo-jmid` | `~/dynamuhsim_demo_jmid_ws` |
| `near_far`, dự phòng | `~/DynamuhSim-Hardware-demo-near-far` | `~/DynamuhSim-Website-demo-near-far` | `feat/demo-near-far` | `~/dynamuhsim_demo_near_far_ws` |
| `jmid_risk`, hơn ở góc khuất | `~/DynamuhSim-Hardware-jmid-risk` | `~/DynamuhSim-Website-jmid-risk` | `feat/jmid-risk-mppi` | `~/dynamuhsim_jmid_risk_ws` |

## Chạy từ đầu trên robot thật

Lần đầu kê bánh khỏi mặt đất, có người giữ nút dừng khẩn cấp và để trống phía sau robot. Không cần nạp lại ESP32.

> Luôn `cd` vào thư mục của phương pháp rồi gõ `bash v4.sh`. **Đừng dùng `~/v4.sh`**: tệp đó chạy mã trong `~/DynamuhSim-Hardware`,
> không phải bản demo. Các lệnh `~/run_web_*.sh` cũng vậy.

Mỗi terminal mới trên Jetson, chạy trước `cd ~/DynamuhSim-Hardware-demo-jmid`. Mỗi lúc chỉ chạy một trong `map`, `demo`, `nav`, `web`.

### 1. Quét và lưu bản đồ mới (BẬT MOTOR)

Đặt robot ở chỗ dễ nhớ, đánh dấu vị trí và hướng đầu: điểm này thành gốc bản đồ. `phong_moi` là tên tự đặt, không dấu, không khoảng trắng.

| Terminal | Lệnh | Việc |
|---|---|---|
| T1 | `bash v4.sh map phong_moi` | Mở SLAM và RViz |
| T2 | `bash v4.sh drive` | `i` tiến, `,` lùi, `j` `l` xoay, `k` dừng |
| T3 | `bash v4.sh mark` | Tới cửa phòng, dừng, gõ `E2.104` rồi Enter. Xong gõ `q` |
| T3 | `bash v4.sh save phong_moi` | Lưu khi T1 **vẫn đang chạy** |

- Đi chậm, quét hết lối rẽ rồi quay về gần điểm đầu. Chờ `Map saved successfully` rồi mới Ctrl+C T2 và T1.
- Lúc quét, camera **không** canh vật thấp hay mép sàn. Tránh cầu thang.
- Chỉnh vị trí phòng: `bash v4.sh edit phong_moi`.

**Bản đồ lưu một lần, dùng chung.** Cả ba phương pháp đều đọc từ `~/maps`, đổi phương pháp không phải quét hay chép lại:

| Tệp trong `~/maps` | Nội dung |
|---|---|
| `TEN.yaml`, `TEN.pgm` | Bản đồ, bắt buộc |
| `TEN_rooms.yaml` | Vị trí phòng, có nếu đã đánh dấu. Tự nạp |
| `TEN_keepout.yaml` và `.pgm` | Vùng cấm. Tự nạp nếu có. Bản đồ mới quét **chưa có** |

### 2. Chạy trên bản đồ đã lưu

```bash
bash v4.sh check               # cổng, camera, model
bash v4.sh maps                # danh sách bản đồ
bash v4.sh demo phong_moi      # motor TẮT, xem trên RViz. Chạy cái này trước, xong Ctrl+C
bash v4.sh web phong_moi       # T1: Nav2 và AI, chờ web. BẬT MOTOR khi web giành quyền lái
bash v4.sh bridge control      # T2: tự lấy đúng thư mục web cùng tên. Chỉ xem thì dùng readonly
bash v4.sh ai                  # T3: dòng đầu phải ghi profile=jmid (hoặc tên phương pháp của thư mục)
```

Trên laptop, mở http://localhost:8080 và đăng nhập:

1. Trang **Bản đồ & Điều hướng**: bấm **Đặt vị trí bắt đầu**, bấm vào chỗ robot đứng, kéo theo hướng đầu robot.
   Tia LiDAR phải khớp tường và mục **Đã định vị trên bản đồ** ghi **Có**.
2. Bấm **Đặt mục tiêu**, chọn điểm gần và trống, rồi bấm **Đi tới**.
3. Dừng bằng **Hủy hành trình** hoặc **STOP**. Đợi robot đứng yên, Ctrl+C T2 rồi T1.

Thử lần đầu: đường trống, sau đó hộp cao khoảng 10 cm cách robot ít nhất 1 m, cuối cùng mới cho người đi ngang.

#### Thử thẳng trên Jetson trước khi qua web

`nav` dùng cùng cấu hình Nav2 và AI như `web`, chỉ khác là đặt đích trong RViz. Cần màn hình Jetson hoặc RustDesk. Ví dụ với `e2_tang2`:

```bash
cd ~/DynamuhSim-Hardware-demo-jmid
bash v4.sh stop                # dừng mọi phiên robot và bridge cũ
bash v4.sh check               # phải thấy /dev/dynamuhsim_base, /dev/rplidar và RealSense
bash v4.sh demo e2_tang2       # motor TẮT: đứng trước camera, xem RViz có thấy người không. Xong Ctrl+C
bash v4.sh nav e2_tang2        # T1: BẬT MOTOR
bash v4.sh ai                  # T2, tùy chọn: xem robot đang chọn LEFT, RIGHT, KEEP hay STOP
```

1. Trong RViz bấm **2D Pose Estimate**, bấm vào chỗ robot đứng và kéo theo hướng đầu robot. Tia LiDAR phải khớp tường.
2. Bấm **Nav2 Goal**, chọn điểm trống. Robot chạy ngay.
3. Dừng: nút dừng khẩn cấp, hoặc Ctrl+C ở T1.

Thử `jmid_risk`: thêm vào cuối, `bash v4.sh nav e2_tang2 social_profile:=jmid_risk`. Thử theo thứ tự: đường trống, một người đứng yên, một người đi tới rồi
dừng, hai người. Log: `~/.local/state/dynamuhsim/logs/demo-*.log`. Tắt bằng Ctrl+C rồi mới chạy `web`.

### 3. Laptop

Dùng nhánh web cùng tên với nhánh robot. Làm một lần:

```bash
cd ~/DynamuhSim-Website
git fetch && git switch feat/demo-jmid && git pull
bash run.sh --build
```

Ba nhánh web hiện giống nhau, nên đổi phương pháp trên robot thì laptop chưa cần build lại. Lần sau dùng `bash run.sh --quick`.

### 4. Khi đổi IP hoặc Wi-Fi

| Máy | Cần làm |
|---|---|
| Jetson, chỉ đổi IP | Chạy lại `bash v4.sh bridge control`, nó tự lấy IP mới và in ra |
| Jetson, Wi-Fi chưa từng cho phép | Bridge báo `Wi-Fi profile is not in PBL6_BRIDGE_WIFI_UUIDS`. Thêm mạng đó một lần, lệnh ở dưới |
| Laptop | Sửa `PBL6_JETSON_BRIDGE_URL=http://IP_JETSON:8765` trong `.env`, rồi `bash run.sh --recreate`. Không cần build lại |

Chỉ thêm Wi-Fi tin cậy. Đang nối vào mạng đó, chạy trên Jetson:

```bash
E=~/DynamuhSim-Website/pbl6-web-bridge/jetson_bridge/.env
U=$(nmcli -g GENERAL.CON-UUID device show wlP1p1s0)
grep -q "$U" "$E" || sed -i "s/^PBL6_BRIDGE_WIFI_UUIDS=.*/&,$U/" "$E"
```

Sửa đúng tệp này: `.env` ở các thư mục web khác chỉ là liên kết tới nó.

### 5. Chỉnh tốc độ tự hành

Hiện tối đa tiến 0,30 m/s, đi ngang 0,18 m/s, xoay 1,0 rad/s (trước 30/12/2026: 0,48, 0,25 và 1,45). Sửa trong
`ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml`:

- `FollowPath`: `vx_max`, `vy_max`, `wz_max`. Để `vx_std` khoảng một nửa `vx_max`.
- `velocity_smoother`: `max_velocity: [tiến, ngang, xoay]` bằng đúng ba số trên, `min_velocity` lấy số âm của ngang và xoay.

Ctrl+C T1 rồi chạy lại là có hiệu lực, không cần build, không cần nạp ESP32: bánh xe tự bám m/s bằng encoder. AI tránh người lấy theo
`vx_max`. Lái tay trên web chỉnh bằng **Giới hạn tốc độ**, không theo tệp này. Mới thử `vx_max` 0,30 và 0,48 trong mô phỏng.

Ở 0,30 m/s, cùng phép thử hộp cao 10 cm như dưới đây, mỗi cảnh một lượt: `jmid` cách hộp 12 cm, `near_far` 10 cm, `jmid` trong hành lang 13 cm,
đều tới đích sau 13 s. Lối chắn kín: không đâm, gần nhất 6 cm. Các số về tránh người trong tài liệu đo ở 0,48 m/s, chưa đo lại.

## Gộp sửa lỗi giữa các nhánh

Sửa lỗi chung ở `feat/jmid-risk-mppi`, rồi trong từng thư mục demo chạy `git merge feat/jmid-risk-mppi`. Tệp `social_profile.txt` giữ nguyên của từng nhánh.

## Robot thấy gì

| Vùng | Cảm biến | Ghi chú |
|---|---|---|
| Người trong góc nhìn camera | YOLO và ảnh độ sâu | Trong góc nhìn, camera quyết định ai là người |
| Người đi lại ngoài góc nhìn | LiDAR (`social_lidar_movers`) | Tự bật với cả ba bản. Người đứng yên vẫn là vật cản, không có dự báo |
| Người vừa đi khuất | Nhớ 2,5 s (`social_memory`) | |
| Vật cao dưới 24 cm và mép sàn | Ảnh độ sâu (`use_depth_costmap`, `use_traversability_costmap`) | LiDAR quét ở 24 cm nên bỏ qua. Giờ bật cả khi chạy bằng web |

Camera thấy sàn từ 0,42 m phía trước, chỉ ở phía trước. Vật thấp ở bên hông, phía sau hoặc sát hơn 0,42 m mà trước đó chưa thấy thì robot không biết.

## Lỗi đã sửa (30/12/2026)

- **Rơi ảnh.** Bộ nhớ chung mặc định của Fast DDS là 512 KB, nhỏ hơn một ảnh màu 921 KB. Thêm luồng độ sâu thì một phần ba đến một nửa
  số ảnh YOLO cần bị mất hoặc tới trễ. Camera giờ dùng 16 MB (`camera_dds.xml`).
- **Lọc sàn bỏ một nửa số ảnh.** Giới hạn 10 Hz với camera 15 Hz thành 7,5 Hz. Giờ dùng mọi ảnh.
- **Chế độ web không dùng ảnh độ sâu** cho vật thấp.
- **Mất cảm biến thì robot chạy tiếp gần 1 s.** Giới hạn giờ là 0,5 s thay cho 1,0 s.
- **Camera, LiDAR hoặc YOLO chết thì không tự bật lại.** Giờ tự bật sau 2 s, robot dừng trong lúc đó.
- **`jmid` không tự bật người do LiDAR thấy.**

## Lỗi đã sửa (31/12/2026)

- **Báo "không tới được mục tiêu" khi robot vẫn đang đi tốt.** `bt_navigator` chỉ chờ planner nhận lệnh trong 200 ms
  (`default_server_timeout`). Jetson bận trả lời trễ một lần là cả chuyến bị hủy. Nay là 2000 ms. Mất tọa độ một nhịp, có người
  đứng ở đích hoặc sát robot cũng không còn làm hỏng chuyến. Kiểm tra: `tests/check_recovery_tree.py`.
- **Đứng khựng trước mặt người, né muộn (`jmid`, `jmid_risk`).** Xem [Gặp người trong hành lang](JMID.md#gặp-người-trong-hành-lang).

## Đã đo

Camera và LiDAR thật, robot đứng yên, đủ Nav2 và AI, không nối ESP32:

| | Trước | Sau, `jmid` | Sau, `near_far` | Sau, `jmid_risk` |
|---|---|---|---|---|
| YOLO | 6,7 đến 10,3 Hz | gần 15 Hz | gần 15 Hz | gần 15 Hz |
| Khoảng trống lớn nhất của YOLO | 676 đến 734 ms | 133 ms | 133 ms | 133 ms |
| Ảnh màu không tới YOLO | 54 / 176 đến 99 / 188 | 4 / 838 | 3 / 656 | 7 / 633 |
| Ảnh độ sâu thiếu ngay từ camera | | 4 / 838 | 3 / 666 | 7 / 675 |
| Muốn đi mà bị dừng oan | | 0 / 1140 lệnh | 0 / 857 | 0 / 774 |

Số ảnh YOLO còn thiếu bằng đúng số ảnh độ sâu thiếu từ camera. Số thứ tự do camera ghi cho thấy ảnh mất trước khi tới phần mềm,
kể cả khi chỉ chạy camera. Chưa rõ nguyên nhân: camera chạy USB 3 ở 5 Gbps và nhật ký hệ thống không báo ngắt kết nối.
Mất một ảnh không làm robot khựng: lệnh lái vẫn phát đều, ảnh sau tới sau 133 ms thay vì 67 ms. Robot chỉ dừng khi mất dữ liệu quá 0,5 s,
tức khoảng 7 ảnh liên tiếp.

Tắt đột ngột chương trình camera khi Nav2 đang ra lệnh đi: robot nhận lệnh dừng sau 0,35 đến 0,37 s (giới hạn cũ: 0,85 s), và nhận lại
lệnh đi sau khi camera tự bật lại, 4 đến 6 s kể từ lúc mất. LiDAR, đo với giới hạn cũ: dừng sau 0,83 s, đi lại lúc 5,4 s.

Lái mô phỏng, cảm biến giả, phần mềm thật của chế độ web, đích cách 4 m, hộp cao 10 cm:

| | Hộp giữa đường | Hành lang 1,2 m, còn lối 65 cm | Hộp chắn kín lối |
|---|---|---|---|
| Chế độ web cũ, chỉ LiDAR (`jmid`) | **đâm** | chưa thử | chưa thử |
| `jmid` | tới, cách hộp 14, 4, 12 cm | tới, cách 15 cm | không đâm, cách 12 cm |
| `near_far` | tới, cách 9 cm | tới, cách 15 cm | không đâm, cách 13 cm |
| `jmid_risk` | tới, cách 12 cm | tới, cách 14 cm | không đâm, cách 11 cm |

Trừ `jmid` với hộp giữa đường (3 lượt), mỗi ô là một lượt, trong cảnh không có người. Các số này cho thấy phần vật thấp hoạt động, không dùng để
xếp hạng ba bản. Xếp hạng với người: [bảng so sánh](SO_DO_DUAL_NEAR_FAR.md#7-bản-nào-tốt-nhất-theo-số-liệu).

**Chưa làm:** chưa bật motor trên robot thật với cấu hình này, chưa thử với người thật. `v4.sh nav` còn thêm bộ giám sát mặt sàn chặt hơn,
có thể đứng lại khi chưa thấy sàn; phép thử lái ở trên không gồm chế độ đó.
