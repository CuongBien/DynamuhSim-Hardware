# Kịch bản demo cho giảng viên · hành lang E2 tầng 2, rộng khoảng 1,8 m

Bản đồ `e2_tang2`, phương pháp `jmid`. Dựa trên phần [Gặp người trong hành lang](JMID.md#gặp-người-trong-hành-lang).
**Phần né người mới chỉ đo trong mô phỏng. Phải tập đủ 6 lượt với người của nhóm trước khi có giảng viên.**

## Chuẩn bị sàn

Dán băng keo ở giữa hành lang. Tọa độ đọc trên RViz, tại các vạch bản đồ rộng 1,71 đến 1,80 m.
Hai chỗ phía ngoài nhô vào, x = 10,0 đến 10,3 và x = 15,0 đến 15,3, ở đó chỉ còn khoảng 1,4 m. Ra tận nơi xem là gì, dời được thì dời.

| Vạch | x, y (m) | Dùng để |
|---|---|---|
| P1 | 5,5 ; 0,5 | Người xuất phát khi robot đi B → A |
| **A** | 7,5 ; 0,65 | Đầu chạy của robot |
| **G** | 10,5 ; 0,83 | Chỗ người đứng yên ở lượt 2, cách B 4 m |
| **B** | 14,5 ; 1,03 | Đầu chạy của robot |
| P2 | 16,5 ; 1,07 | Người xuất phát khi robot đi A → B |

- Lượt lẻ robot đi A → B, lượt chẵn đi B → A, nên không phải lái robot về.
- "Phía ngoài" là phía có dãy cột đều trên bản đồ (y lớn). "Phía tường" là phía đối diện (y nhỏ).
- **Người luôn lệch về phía ngoài, để trống phía tường cho robot.** Robot chọn bên có nhiều chỗ hơn, nên cách này giúp biết trước nó đi bên nào.
- Giảng viên đứng ở sảnh, từ x = 21,5 trở đi, không đứng trong đoạn P1 đến P2. Có cầu thang gần đó, nhắc mọi người.
- Một người cầm nút dừng khẩn cấp, đi sau robot 1,5 đến 2 m. Trước mỗi lượt, người này ra phía sau robot.

## Sáu lượt chạy

"Người 1", "Người 2" là thành viên nhóm đã tập. Đi khoảng 1 m/s, tức đi bộ chậm.
Người chỉ bắt đầu đi khi robot đã quay mặt về phía mình và bắt đầu chạy.

### Lượt 1 · Đường trống (A → B)

- **Người:** không ai trong hành lang.
- **Robot:** đi thẳng giữa hành lang tới B, tối đa 0,30 m/s.
- **Nói:** robot tự định vị và tự đi trên bản đồ đã quét.

### Lượt 2 · Một người đứng yên (B → A)

- **Người 1:** đứng sẵn ở G, lệch 20 cm về phía ngoài, quay mặt về robot. Đứng yên tới khi robot qua hẳn.
- **Robot:** còn khoảng 3 m thì dạt sang phía tường, đi qua, rồi về giữa hành lang.
- **Nói:** robot dạt ngang bằng bánh mecanum, mũi vẫn hướng dọc hành lang.

### Lượt 3 · Một người đi ngược chiều (A → B)

- **Người 1:** từ P2 đi thẳng về phía robot, lệch 20 cm về phía ngoài. Giữ nguyên tốc độ và hướng, không né, không chậm lại. Qua robot rồi đi tiếp tới P1.
- **Robot:** xét người từ khoảng 6 m, chốt bên khi còn 4,5 m, nép xong trước khi hai bên gặp nhau.
- **Nói:** robot né theo dự báo người sẽ ở đâu, không đợi tới gần.

### Lượt 4 · Người đi tới rồi dừng trước mặt (B → A)

- **Người 1:** từ P1 đi về phía robot, lệch 20 cm về phía ngoài. Còn cách robot 1,5 m thì dừng và đứng yên, như đang xem điện thoại. Không bước tránh.
- **Robot:** đi ngang sang phía tường, rồi mới tiến qua.
- **Nói:** người đổi ý giữa chừng, robot vẫn tìm được lối.

### Lượt 5 · Hai người đi hàng một (A → B)

- **Người 1:** từ P2 đi về phía robot, lệch 20 cm về phía ngoài. Không lệch hơn, để vai không vướng hai chỗ nhô.
- **Người 2:** đi ngay sau, cách 1 m, **cùng một bên** với Người 1.
- Cả hai đi thẳng qua robot tới P1, không tách sang hai bên.
- **Robot:** ở phía tường tới khi qua cả hai, rồi mới về giữa.
- **Nói:** dự báo tính chung cho cả nhóm, không tính riêng từng người.

### Lượt 6 · Hai người chắn kín, rồi nhường (B → A)

- **Người 1** (phía ngoài) và **Người 2** (phía tường): đi sánh vai từ P1, mỗi người cách giữa hành lang khoảng 30 cm. Người 1 nghiêng vai khi qua chỗ nhô ở x = 10,2. Còn cách robot 1,5 m thì cùng dừng, giả vờ nói chuyện.
- Đứng yên, đếm thầm 10 giây.
- **Người 2** lùi một bước, rồi bước sang đứng sau lưng Người 1. Phía tường giờ trống. Cả hai đứng yên.
- **Robot:** chờ ở cách khoảng 1,2 m, không chen. Khi có lối thì đi qua phía tường tới A.
- **Nói:** không có lối an toàn thì robot chờ, có lối thì tự đi tiếp.

## Không làm trước giảng viên

- **Hai người dừng so le hai bên.** Trong mô phỏng, cả ba lượt chạm người và lượt duy nhất không tới đích đều ở cảnh này.
- Chạy, bước ngang vào trước robot khi còn dưới 1,5 m, hoặc bước ra từ cửa phòng.
- Từ 4 người trở lên ở phía trước robot. Phần né trong hành lang chỉ nhận 1 đến 3 người.

Giảng viên muốn tự thử thì mời làm lại **lượt 3**, mỗi lần một người.

## Khi có sự cố

| Thấy | Làm |
|---|---|
| Robot tới gần người dưới 30 cm mà chưa dạt sang bên | Bấm dừng khẩn cấp. Người đứng yên, không nhảy tránh |
| Robot đứng yên quá 20 giây dù đã có lối | Hủy hành trình, mọi người ra khỏi đoạn A đến B, gửi lại đích |
| Tia LiDAR lệch tường trên RViz | Dừng, đặt lại vị trí bắt đầu rồi mới chạy tiếp |

## Tập trước

Chạy đủ 6 lượt, mỗi lượt 3 lần. Lượt nào có một lần chạm người hoặc phải bấm dừng thì bỏ khỏi buổi demo.
Lượt 1, 2, 3 là phần lõi. Nếu thiếu thời gian, bỏ lượt 5 trước; khi đó robot đang ở A, nên chạy lượt 1 lại để đưa nó sang B cho lượt 6.

## Số liệu được phép nói

- Mô phỏng hành lang 1,77 m, 8 tình huống, 1 đến 2 người: 95/96 lượt tới đích, 1 lượt chạm người, khe hở nhỏ nhất trung vị 27 đến 29 cm.
  Nói rõ đây là mô phỏng.
- [Bảng 37](BANG_37_HIEU_NANG.md): 19/30 lượt tới đích trên robot thật là số **trước** bản né hành lang ngày 31/12. Không dùng nó làm kết quả của demo này.
