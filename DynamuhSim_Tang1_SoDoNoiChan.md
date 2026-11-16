# DYNAMUHSIM — BẢNG ĐẤU NỐI PHẦN CỨNG TẦNG 1 (ĐÃ ĐẢO HAI BÊN TRÁI/PHẢI)

> **Trạng thái:** Phương án đấu nối đề xuất từ các cuộc trao đổi và ảnh robot thật, **chưa xác nhận từng dây thực tế bằng đồng hồ đo**.  
> **Phạm vi:** Chỉ tầng 1: 4 động cơ GA25-379 DC 12 V 280 RPM (6 dây/động cơ, có encoder), 2 L298N, ESP32-S3 + GPIO Extension Board, IMU (mã ghi ban đầu “ICM-29048”, **nghi là ICM-20948**), bộ pin 4 × 18650. Không bao gồm Jetson, LiDAR, camera depth.

## 0. Cập nhật theo dây đã lắp trên robot (05/11/2026)

**Hai nhóm động cơ trái/phải đang đấu đảo so với phương án ban đầu.** Để tránh phải tháo dây, tài liệu cập nhật theo thực tế:

- **L298N #1** (vẫn sử dụng GPIO12,4,5,13,6,7) → **hai động cơ bên phải**: FR, RR.
- **L298N #2** (vẫn sử dụng GPIO14,8,9,15,10,11) → **hai động cơ bên trái**: FL, RL.
- Đầu ra kênh A tương ứng **bánh trước**, kênh B tương ứng **bánh sau** ở mỗi bên. **Giả định:** chỉ đảo *bên trái/phải*, không đảo *trước/sau*. Nếu kênh A/B cũng bị đấu đảo, phải cập nhật theo kiểm tra thực tế.
- **Encoder:** giữ bảng GPIO encoder theo *bánh vật lý* (FL/RL/FR/RR) vì bạn mới xác nhận việc đảo dây động cơ vào driver, **chưa xác nhận encoder có bị đảo theo hay không**. Nếu đã đổi cả dây encoder, xem mục 4 và bảng thay thế ở đó.
- Đây là thay đổi **ánh xạ điều khiển trong phần mềm** tương ứng với dây hiện tại; không tự ý đảo nguồn, nối tắt đầu ra hoặc tăng PWM để kiểm tra.

## 1. Quy ước vị trí và tên gọi

Nhìn từ trên xuống, **đầu robot ở phía trước**:

```text
                   PHÍA TRƯỚC
             FL                 FR
       (Motor 1)           (Motor 3)

                ESP32-S3

             RL                 RR
       (Motor 2)           (Motor 4)
                    PHÍA SAU
```

- **Driver L298N #1:** đang **đấu tới bánh bên phải** — kênh A: FR; kênh B: RR (vị trí vật lý của bo driver không quyết định bên bánh).
- **Driver L298N #2:** đang **đấu tới bánh bên trái** — kênh A: FL; kênh B: RL.
- Mỗi động cơ dùng **một kênh riêng** trên L298N.
- Hướng quay cần kiểm tra thực tế: có thể phải đảo cặp M+/M− hoặc đổi logic IN1/IN2 tùy hướng lắp.

## 2. ESP32-S3 ↔ L298N #1 (hai bánh PHẢI — đã đảo)

| L298N #1 | ESP32-S3 | Công dụng |
|---|---|---|
| ENA | GPIO12 | PWM tốc độ FR |
| IN1 | GPIO4 | Chiều quay FR |
| IN2 | GPIO5 | Chiều quay FR |
| ENB | GPIO13 | PWM tốc độ RR |
| IN3 | GPIO6 | Chiều quay RR |
| IN4 | GPIO7 | Chiều quay RR |
| GND | GND chung | Mass tín hiệu |
| OUT1, OUT2 | Hai dây **M+, M−** của FR | Đầu ra công suất động cơ |
| OUT3, OUT4 | Hai dây **M+, M−** của RR | Đầu ra công suất động cơ |
| `+12V` / `Vs` | Nhánh nguồn **12 V đã ổn áp, đủ dòng** | Nguồn công suất, **không nối vào GPIO** |

**Tháo jumper ENA/ENB** nếu dùng PWM từ ESP32-S3. **Không tự ý nối chân `5V` trên L298N** sang đường 5 V chung: chân này có thể là ngõ ra hoặc ngõ vào tùy jumper `5V-EN` và phiên bản module. Xác minh module trước khi cấp điện.

## 3. ESP32-S3 ↔ L298N #2 (hai bánh TRÁI — đã đảo)

| L298N #2 | ESP32-S3 | Công dụng |
|---|---|---|
| ENA | GPIO14 | PWM tốc độ FL |
| IN1 | GPIO8 | Chiều quay FL |
| IN2 | GPIO9 | Chiều quay FL |
| ENB | GPIO15 | PWM tốc độ RL |
| IN3 | GPIO10 | Chiều quay RL |
| IN4 | GPIO11 | Chiều quay RL |
| GND | GND chung | Mass tín hiệu |
| OUT1, OUT2 | Hai dây **M+, M−** của FL | Đầu ra công suất động cơ |
| OUT3, OUT4 | Hai dây **M+, M−** của RL | Đầu ra công suất động cơ |
| `+12V` / `Vs` | Nhánh nguồn **12 V đã ổn áp, đủ dòng** | Nguồn công suất |

> Các GPIO4–15 là lựa chọn đấu chân **đề xuất**, chưa được đối chiếu sơ đồ mạch của chính xác phiên bản ESP32-S3 và extension board. Chỉ cắm vào **hàng S (Signal)** đúng cột GPIO; không nhầm sang **V** (nguồn) hoặc **G** (mass).

## 4. Sáu dây của mỗi động cơ GA25-379

Động cơ có **2 dây công suất** + **4 dây encoder**.

| Nhãn dây / tín hiệu | Nối vào | Ghi chú |
|---|---|---|
| **M+** | Một đầu ra kênh L298N (OUT1 hoặc OUT3) | Dây công suất động cơ |
| **M−** | Đầu ra còn lại cùng kênh (OUT2 hoặc OUT4) | Dây công suất động cơ |
| **V** | Nguồn encoder **theo đúng datasheet** | Có thể 3,3 V hoặc 5 V, **không mặc định 3,3 V** |
| **G** | GND chung | Mass encoder |
| **A** (thường màu vàng) | GPIO đọc encoder A | Tín hiệu xung |
| **B** (thường màu xanh lá) | GPIO đọc encoder B | Tín hiệu xung lệch pha |

**Quan trọng:** Màu vàng/xanh lá ↔ A/B là giả định từ phiên bản thường gặp, **phải đối chiếu với nhãn/giắc hoặc datasheet của motor đang dùng**. Dây `V` và `G` là nguồn cho encoder, không phải nguồn cấp 12 V cho động cơ. **Không nối A/B vào OUT của L298N.** Nếu encoder xuất tín hiệu 5 V, cần chuyển mức phù hợp trước khi vào ESP32-S3 (GPIO chỉ chấp nhận logic 3,3 V).

### Chân GPIO đọc encoder — bản dự kiến

| Bánh | Encoder A (vàng, cần xác minh) | Encoder B (xanh lá, cần xác minh) |
|---|---|---|
| **FL** | GPIO1 | GPIO2 |
| **RL** | GPIO18 | GPIO21 |
| **FR** | GPIO35 **(cần kiểm tra)** | GPIO36 **(cần kiểm tra)** |
| **RR** | GPIO37 **(cần kiểm tra)** | GPIO38 **(cần kiểm tra)** |

**Chưa nên cắm GPIO35–38:** Một số ESP32-S3 dùng GPIO35/36/37 (và các chân liền kề tùy module) cho PSRAM/flash nội bộ hoặc chức năng đặc biệt. Trên board trong ảnh thấy module ESP32-S3 nhưng chưa xác định chính xác biến thể bộ nhớ. Khi chốt model board, hãy kiểm tra pinout và thay 4 GPIO này bằng các chân GPIO rảnh thực sự. **Không mặc định những chân này khả dụng.** GPIO1/2/18/21 cũng cần bảo đảm không bị phần cứng khác chiếm dụng.

### Nếu dây encoder cũng bị đổi bên

**Chưa xác nhận.** Nếu bạn đã nối hai kênh encoder bên trái vào các GPIO dự kiến cho bên phải (và ngược lại), phải ánh xạ lại như sau *theo các đầu dây thật*, không đổi chân cắm khi không cần:

| Vị trí bánh thật | GPIO encoder nếu ĐÃ đảo cả bộ encoder trái/phải |
|---|---|
| FL | GPIO35 / GPIO36 — **chưa được xác nhận dùng được trên ESP32-S3** |
| RL | GPIO37 / GPIO38 — **chưa được xác nhận dùng được** |
| FR | GPIO1 / GPIO2 |
| RR | GPIO18 / GPIO21 |

Nếu **chỉ đảo cặp dây motor M+/M− qua hai driver** thì **giữ nguyên** bảng encoder ngay phía trên. Đừng dùng đồng thời hai bảng; chọn theo đấu nối thực tế.

### Bảng từ động cơ sang đầu ra L298N

| Bánh | Driver | Cặp dây motor |
|---|---|---|
| FR | L298N #1 | M+ → OUT1; M− → OUT2 |
| RR | L298N #1 | M+ → OUT3; M− → OUT4 |
| FL | L298N #2 | M+ → OUT1; M− → OUT2 |
| RL | L298N #2 | M+ → OUT3; M− → OUT4 |

## 5. IMU ↔ ESP32-S3 (giao tiếp I²C)

**Mã cảm biến cần xác minh:** Bạn gọi là *ICM-29048*; nhiều khả năng là *ICM-20948*. Trên ảnh đã nhìn thấy VCC, GND, SCL, SDA, NCS, ADO. Các chân còn lại tùy phiên bản breakout, không nên suy đoán tên chỉ từ số lượng 10 chân.

| Chân IMU | Kết nối đề xuất | Trạng thái |
|---|---|---|
| **VCC** | Nguồn đúng loại breakout (có thể 3,3 V) | Bắt buộc, **xác nhận trước** |
| **GND** | GND ESP32-S3 | Bắt buộc |
| **SDA** | GPIO16 | Bắt buộc cho I²C |
| **SCL** | GPIO17 | Bắt buộc cho I²C |
| **NCS / CS** | Đảm bảo mức HIGH phù hợp | Có thể đã kéo lên sẵn trên module; **không mặc định để hở** |
| **ADO / AD0** | Mức chọn địa chỉ I²C (0x68/0x69) | Có thể đã được định mức trên breakout; không mặc định để hở |
| **INT** (nếu có) | Không kết nối | Chỉ cần nếu dùng ngắt |
| **FSYNC / FSY** (nếu có) | Không kết nối | Không cần đọc I²C cơ bản |
| **AUX_SCL / ACL** (nếu có) | Không kết nối | Giao tiếp phụ |
| **AUX_SDA / ADA** (nếu có) | Không kết nối | Giao tiếp phụ |

**CẢNH BÁO LOGIC:** ICM-20948 dạng chip dùng logic khoảng **1,8 V**, không tự động tương thích với SDA/SCL **3,3 V**. Chỉ nối thẳng SDA/SCL ESP32-S3 khi đúng breakout **đã có chuyển mức** và hỗ trợ logic I²C 3,3 V. Nếu không, cần bộ chuyển mức và nguồn phù hợp. Đọc sơ đồ/nhãn mặt sau module trước khi bật điện.

## 6. Nguồn điện — phải xác minh trước khi bật

Trong ảnh robot có **hộp 4 viên Li-ion 18650**, trên viên pin thấy ghi **3,7 V**. **Chưa xác minh hộp pin mắc 4S, 2S2P hay cấu hình khác.**

- **Nếu 4S:** điện áp danh định 14,8 V; sạc đầy có thể đạt **16,8 V**. Không cấp thẳng 4S vào động cơ 12 V hoặc jack `DC 6.5–9V` trên GPIO Extension Board.
- Kiểm tra điện áp bằng đồng hồ tại **đầu ra hộp pin đã ngắt khỏi robot**, sau đó xác định mạch BMS/bảo vệ và khả năng chịu dòng.
- Đề xuất một **nhánh 12 V điều áp đủ dòng** cấp `Vs/+12V` cho cả hai L298N; một **nhánh 5 V điều áp** cấp ESP32-S3 qua đúng chân nguồn tương thích với board thật.
- **GND chung:** GND nguồn, ESP32-S3, hai L298N, encoder và IMU phải có điểm tham chiếu chung.
- Cần **cầu chì, công tắc/ngắt khẩn cấp phù hợp, bảo vệ pin và dây đủ tiết diện**. Không dùng breadboard trắng để tải dòng động cơ.
- L298N bị **sụt áp và nóng** khi tải lớn; đo dòng hoạt động/khởi động/kẹt rotor của từng GA25-379 để đánh giá driver có đủ tải không.
- Nếu cấp nguồn cho ESP32-S3 bằng USB lúc lập trình, tránh vô tình nối song song các nguồn 5 V không có bảo vệ phù hợp.

```text
HỘP PIN 4 × 18650 (CHƯA XÁC MINH CẤU HÌNH)
  │
  ├─ BMS/bảo vệ + cầu chì + công tắc/E-stop
  │    ├─ Bộ DC-DC 12 V, đủ dòng ──┬── Vs L298N #1 ── FR, RR
  │    │                           └── Vs L298N #2 ── FL, RL
  │    └─ Bộ DC-DC 5 V ───────────────> ESP32-S3 (đúng ngõ vào 5 V)
  │                                       └─ IMU/encoders: nguồn đúng điện áp riêng
  └─ GND chung tất cả các nhánh
```

## 7. Kiểm tra theo thứ tự an toàn

**Bước kiểm tra riêng cho cách đấu đảo bên:** nâng 4 bánh khỏi mặt đất; lần lượt ra lệnh chỉ cho kênh A driver #1, kênh B driver #1, kênh A driver #2, kênh B driver #2 quay ở PWM thấp. Xác nhận lần lượt đúng **FR → RR → FL → RL**. Nếu thứ tự khác, sửa lại mapping phần mềm hoặc bảng chân theo thực tế; không dựa chỉ vào tên L298N hay chiều quay. Sau đó kiểm tra chiều quay và chiều đếm encoder riêng từng bánh.


- [ ] Tháo pin/ngắt nguồn trước khi cắm, rút, đổi dây.
- [ ] Xác nhận **hộp pin 4 viên mắc kiểu gì**, đo điện áp đầu ra và kiểm tra BMS.
- [ ] Xác nhận **model ESP32-S3 cụ thể**, những GPIO còn trống và giới hạn cấp nguồn của extension board.
- [ ] Xác nhận **pinout motor 6 dây** và **điện áp encoder / mức tín hiệu A-B** từ datasheet hoặc kiểm tra có kiểm soát.
- [ ] Xác nhận **mã IMU và mạch chuyển mức logic trên breakout**.
- [ ] Kiểm tra hai L298N đã tháo jumper ENA/ENB nếu điều khiển PWM; xác nhận jumper `5V-EN`/nguồn logic.
- [ ] Đo kiểm DC-DC 12 V và 5 V **trước khi nối tải**.
- [ ] Đo kiểm chạm chập +/−, kiểm tra GND chung.
- [ ] Nâng robot khỏi mặt đất, thử **mỗi động cơ một lần** ở PWM thấp.
- [ ] Đọc encoder A/B để xác nhận số xung và chiều đếm.
- [ ] Đọc I²C và xác nhận địa chỉ/các trục IMU.

## 8. Tổng kết chân ESP32-S3 được đề xuất

| Chức năng | GPIO |
|---|---|
| L298N #1 — **FR/RR** — ENA / IN1 / IN2 / ENB / IN3 / IN4 | **12 / 4 / 5 / 13 / 6 / 7** |
| L298N #2 — **FL/RL** — ENA / IN1 / IN2 / ENB / IN3 / IN4 | **14 / 8 / 9 / 15 / 10 / 11** |
| Encoder FL — A / B | **1 / 2** |
| Encoder RL — A / B | **18 / 21** |
| Encoder FR — A / B | **35 / 36 — CHƯA CHỐT** |
| Encoder RR — A / B | **37 / 38 — CHƯA CHỐT** |
| IMU I²C — SDA / SCL | **16 / 17** |

**Quy tắc:** Đây là *bảng phân chân phần mềm/dự kiến* để triển khai robot, không phải xác nhận rằng mọi dây trong ảnh hiện đã được cắm đúng. Chỉ lắp nguồn và vận hành sau khi hoàn tất các mục xác minh.

## 9. Bảng ánh xạ lệnh cho firmware sau khi đảo hai bên

| Bánh vật lý | Driver | PWM | IN chiều 1 | IN chiều 2 |
|---|---|---|---|---|
| **FR** (trước phải) | #1, kênh A | GPIO12 | GPIO4 | GPIO5 |
| **RR** (sau phải) | #1, kênh B | GPIO13 | GPIO6 | GPIO7 |
| **FL** (trước trái) | #2, kênh A | GPIO14 | GPIO8 | GPIO9 |
| **RL** (sau trái) | #2, kênh B | GPIO15 | GPIO10 | GPIO11 |

> Với bánh Mecanum, chỉ thay mapping điều khiển phù hợp với dây thực tế; không đổi tùy tiện dấu tốc độ trong công thức động học. Kiểm tra chiều dương thực tế của từng bánh và cấu hình dấu ở lớp phần mềm sau khi kiểm thử.
