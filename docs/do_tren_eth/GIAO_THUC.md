# Giao thức đo trên cảnh ETH (khoá 2026-12-30, trước khi chạy mô hình nào)

**Tập test:** BIWI Walking Pedestrians, cảnh `seq_eth` (Pellegrini và cộng sự, ICCV 2009). 360 người thật, 12,9 phút.
Nguồn: https://data.vision.ee.ethz.ch/cvl/aem/ewap_dataset_full.tgz, SHA-256 403f0afc64f2635a28dd7960ede97fde947c38335f3c0fb131a260b4d2ffd203.

**Vì sao chỉ cảnh này:** JMID và mạng xa của Near-Far đã train trên hotel, univ, zara1, zara2. Mạng xa của dual là checkpoint ETH
của tác giả, cũng train trên bốn cảnh đó. Không bản nào train trên eth.

**Đã dùng eth vào việc gì trước đây (phải khai):** điểm của JMID trên eth từng được in ra lúc train để tham khảo, không dùng để chọn.
Phần trọng số trộn và độ lệch của dual được khớp trên cả năm cảnh, gồm eth, nên dual có lợi thế nhỏ. Bộ né chưa từng lái trên eth.

**Không chỉnh gì sau khi xem kết quả.** Mọi cảnh và mọi chỉ số ghi dưới đây đều được báo, kể cả khi bất lợi.

## A. Dự báo
- 8 mốc quan sát (3,2 s), 12 mốc dự báo (4,8 s), cách 0,4 s, trượt 1 mốc. Người phải có đủ 20 mốc, cửa sổ có từ 2 người (luật của Social-GAN).
- A1: file `biwi_eth.txt` của Social-GAN/Social-STGCNN, để so với số trong bài báo. Phải tái lập được 0,64/1,11 của Social-STGCNN.
- A2: bản gốc `obsmat.txt`, 6 khung = 0,4 s, tốc độ thật. **Kết luận lấy từ A2.**
- Mô hình: vận tốc không đổi (Schöller 2020), Social-STGCNN, dual, Near-Far, JMID (`jmid_risk` dùng đúng dự báo này),
  và JMID khi giấu mọi người khác đi (đo phần đóng góp của tương tác xã hội).
- 20 mẫu mỗi mô hình. JMID: 20 kịch bản như trên robot. Social-STGCNN: cách lấy mẫu của tác giả. dual và Near-Far: 20 đường lệch
  theo Gauss của chính nó, một số ngẫu nhiên cho cả đường. Vận tốc không đổi: góc lệch chuẩn 25° như OUR-S.
- Chỉ số: ADE, FDE của dự báo trung bình; minADE20, minFDE20; JADE20, JFDE20 (Weng 2023); trượt quá 2 m; người dự báo đâm nhau
  dưới 0,2 m; KDE-NLL (Ivanovic và Pavone 2019); bao phủ của vùng 80 %.
- KTC 95 %: bootstrap theo khối 30 s, theo cặp.

## B. Lái
- Người đi đúng quỹ đạo gốc đúng thời gian, không phản ứng với robot. Vật cản từ map.png của tác giả. LiDAR, costmap, collision_monitor, hồi phục như world.py.
- Bốn tuyến 8 m qua tâm luồng người (5,4; 5,4): xuôi, ngược, cắt ngang từ hai phía. Mỗi tuyến bắt đầu mỗi 30 s, lệch nhau 7,5 s. Không lọc cảnh nào.
- Giới hạn 45 s. Thân robot 25,5 × 22 cm, người bán kính 0,25 m.
- Cấu hình: không AI, dual, Near-Far, JMID, jmid_risk, đúng thông số đang có trên nhánh.
- Chỉ số (Francis 2025 bảng I, Chen 2019): thành công (tới đích, không chạm người khi robot đang chạy, không chạm tường), va chạm, hết giờ, thời gian, quãng đường, SPL,
  thời gian đứng, khoảng cách nhỏ nhất, PSC 0,5 m tâm tới tâm, thời gian trong 1,2 m, TTC nhỏ nhất, gia tốc, độ giật.
