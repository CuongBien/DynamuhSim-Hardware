# Xử lý sự cố mạng — phía Jetson/Hardware

Hướng dẫn đầy đủ: `DynamuhSim-Website/docs/NETWORK_TROUBLESHOOTING.md`. Tóm tắt các bước làm trên Jetson:

1. Chẩn đoán (không thay đổi gì trên máy):

   ```bash
   bash ~/pbl6-web-bridge/jetson_bridge/diag_jetson.sh <IP_LAPTOP> 20
   ```

2. Đọc VERDICT:
   - `WIFI_POWER_SAVE_ON`: thử `sudo iw dev <iface> set power_save off` (tạm thời), đo lại; lâu dài `sudo nmcli connection modify <ssid> 802-11-wireless.powersave 2`.
   - `BRIDGE_IP_CHANGED`: hotspot cấp IP mới ⇒ sửa `PBL6_BRIDGE_HOST` trong `jetson_bridge/.env` và `PBL6_JETSON_BRIDGE_URL` trên laptop, restart bridge và backend.
   - `DDS_ON_WIFI`: stack đang chạy với discovery SUBNET ⇒ khởi động lại bằng `start_web_nav.sh` / `start_web_robot.sh` của nhánh này.
   - Nhiệt độ cao / tegrastats tải cao: kiểm tra quạt, nguồn; đóng tab camera không cần.
3. Robot dừng khi mạng chập là **đúng thiết kế** (dead-man 1.0 s). Không tăng `command_timeout_s` hay `PBL6_CONTROL_LEASE_MS` để che lỗi mạng; sau khi mạng ổn định, acquire lại quyền trên website.
4. Luôn có E-stop vật lý; Wi-Fi/website không thay thế nó.

Khởi động (thứ tự):

```bash
cd ~/DynamuhSim-Hardware && ./start_web_nav.sh
```

```bash
bash ~/pbl6-web-bridge/jetson_bridge/start.sh
```

Sau đó chạy website trên laptop (`./run.sh` trong repo Website).
