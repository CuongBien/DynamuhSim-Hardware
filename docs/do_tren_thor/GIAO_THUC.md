# Giao thức đo trên THÖR-MAGNI (khoá 2026-12-30, trước khi chạy mô hình nào)

**Dữ liệu:** THÖR-MAGNI v2.0 (Zenodo 13865754, CC BY 4.0), **ngày 17/05/2022**, cả 10 phiên, 5 kịch bản (1A, 1B, 2, 3A, 3B), mỗi phiên khoảng 4 phút.
Người thật, đo bằng motion capture 100 Hz.

**Vì sao ngày này:** mọi mạng ở đây chỉ học từ ngày 12/05, 13/05, 30/09 của bộ này (và ETH/UCY). Ngày 18/05 là tập test đã khoá, đã mở một lần
ở J10 (28/12/2026), lần này không đọc.

**Phải khai:** ngày 17/05 là tập validation. Nó đã được xem nhiều lần khi phát triển (chọn Near-Far, đo độ bất định, vòng kín không tường), nên đây
không phải phép thử mù như ETH. Các mạng của ta học trong cùng căn phòng (ngày khác). Bộ né với tường của phòng này thì chưa từng chạy.

**Không chỉnh gì sau khi xem kết quả.** Mọi phiên và mọi chỉ số ghi dưới đây đều được báo, kể cả khi bất lợi.

## A. Dự báo
- 8 mốc quan sát (3,2 s), 12 mốc dự báo (4,8 s), cách 0,4 s, trượt 0,4 s. Người phải có đủ 20 mốc. Vị trí thật, không nhiễu.
  0,7 s gần nhất đưa vào mạng ở 10 Hz như trên robot (ETH chỉ có 0,4 s nên phải nội suy).
- Mô hình và chỉ số: như giao thức ETH (đi thẳng đều, Social-STGCNN, dual, Near-Far, JMID, JMID giấu người khác).
- Bảng chính: cửa sổ có từ 2 người. Bảng phụ: ADE/FDE theo kiểu chuyển động của metrics.motion (đi thẳng, rẽ từ 45°, dừng, còn lại).
- JMID gốc (JRDB, nguyên trạng), 2 s: mỗi 4 cửa sổ lấy 1 để vừa thời gian, mọi mô hình trong bảng đó dùng đúng các cửa sổ ấy.
- KTC 95 %: bootstrap theo phiên (10 phiên), theo cặp.

## B. Lái
- Căn phòng từ bản đồ của tác giả (1 px = 1 cm): chỗ gần đen là vật cản, vùng xám trên sàn thì đi được. Người đi đúng quỹ đạo gốc, không phản ứng với robot.
- Bốn tuyến, không lọc cảnh nào: dọc phòng (-3,5; -0,3) tới (4,5; -0,3) và ngược lại, 8 m; ngang phòng (0,9; -2,9) tới (0,9; 2,6) và ngược lại, 5,5 m.
  Mỗi tuyến xuất phát mỗi 60 s, bốn tuyến lệch nhau 15 s.
- Kịch bản 3A, 3B có robot thật của tác giả chạy trong phòng. Mô phỏng không có con robot đó.
- Giới hạn 45 s, cấu hình, thông số và chỉ số như giao thức ETH.
