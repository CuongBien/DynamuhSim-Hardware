# Mốc phiên bản điều khiển motor qua web

Tag Git: `working-web-motors-v1`.

Lưu phiên bản sau khi hoàn tác lượt tích hợp encoder/RPM. Người vận hành xác
nhận điều khiển motor qua web đã chạy được trước lượt tích hợp đó.

- Firmware chính: environment `esp32-s3-devkitc-1`.
- Motor GPIO và mixer Mecanum giữ nguyên.
- FL/RL invert=true; FR/RR invert=false.
- Encoder chính disabled, RPM=null; chưa tích hợp đo RPM thật.
- Wi-Fi/HTTP/session, STOP, TTL và watchdog được giữ lại.
- IMU còn lỗi ngắt quãng; không coi mốc này là xác nhận IMU đã ổn định.
- Sau hoàn tác: build SUCCESS; 6 test điều khiển/backend và frontend PASS.
  Chưa upload hoặc thử phần cứng tự động.

Các file cấu hình riêng `include/config/network_secrets.h`, `server/.env`,
`.venv`, `.pio` không được lưu trong Git. Chúng vẫn giữ nguyên trên máy này;
khi chuyển máy phải cấu hình lại từ các file `.example`.

Xem mốc đã lưu:

```sh
git show --stat working-web-motors-v1
```

Tạo nhánh để sửa tiếp:

```sh
git switch -c work/next-changes
```

Tạo nhánh từ mốc cũ khi cần đối chiếu/khôi phục (lưu công việc đang sửa trước):

```sh
git switch -c restore/working-web-motors working-web-motors-v1
```

Đổi phiên bản source không tự thay firmware đang nằm trên ESP32 hoặc tiến trình
server đang chạy. Cần build/upload và khởi động lại server khi muốn dùng bản đó.
Repository hiện lưu cục bộ; chưa cấu hình remote hoặc đẩy lên dịch vụ bên ngoài.
