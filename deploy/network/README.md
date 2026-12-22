# Thử tắt IPS trên RTL8822CE của Jetson

Áp dụng cho module NVIDIA `rtl8822ce` và card PCI `10ec:c822`. Cấu hình
này chỉ thay đổi IPS (Inactive Power Save). Nó có thể tăng tiêu thụ điện khi
card nhàn rỗi. Đây là phép thử để giảm số lần tắt và bật lại card. Chưa có
bằng chứng IPS gây ra lỗi MalfTLP trên Jetson Linux R39.2.2.

Từ thư mục gốc của Hardware, chạy lệnh sau để xem trạng thái hiện tại,
phương án thử và các bộ đếm lỗi PCIe từ lúc khởi động. Lệnh chỉ đọc.

```bash
bash deploy/network/check-rtl8822ce.sh
```

Chỉ thử trong phiên bảo trì khi robot đã dừng và có thể truy cập Jetson
tại chỗ hoặc qua Ethernet. Nếu đã có tùy chọn `rtw_ips_mode` khác trong
cấu hình nạp module, cần kiểm tra xung đột trước. Trên máy đã kiểm tra,
module này không nằm trong `/boot/initrd`.

Để cài cho lần khởi động sau, ở terminal quản trị trong thư mục repo,
chạy lệnh sau khi đã kiểm tra nội dung file. Lệnh từ chối ghi đè file có sẵn.

```bash
file=90-dynamuhsim-rtl8822ce.conf
test ! -e "/etc/modprobe.d/$file" && install -o root -g root -m 0644 "deploy/network/$file" "/etc/modprobe.d/$file"
```

Không tháo module đang giữ kết nối. Sau lần khởi động tiếp theo, kiểm tra
lại bằng script trên. Dòng `Running rtw_ips_mode=0` xác nhận driver đã
nhận tham số. So sánh bộ đếm AER trước và sau cùng một phiên sử dụng.
Nếu lỗi quay lại, ghi thời gian và lưu log trước khi tắt máy.

```bash
journalctl -k -b | grep -Ei 'rtl88x2ce|MalfTLP|AER:|Unhandled context fault|pcie1r'
journalctl -b -u NetworkManager -u wpa_supplicant | grep -Ei 'DISCONNECTED|ssid-not-found|link timed out'
```

Để hoàn tác, đổi đuôi file cấu hình do mình cài thành `.disabled`
ở terminal quản trị rồi khởi động lại trong phiên bảo trì.

```bash
file=/etc/modprobe.d/90-dynamuhsim-rtl8822ce.conf
mv -n "$file" "$file.disabled"
```


## Ghi tín hiệu trong khi di chuyển

Để lưu 15 phút đo tại Jetson kể cả khi mất SSH, chạy trong thư mục Hardware

```bash
systemd-run --user --collect --unit=nav-wifi-log /usr/bin/python3 "$PWD/deploy/network/record_wifi.py" --seconds 900 --ping
```

Dữ liệu CSV ở `~/.local/state/dynamuhsim/logs/wifi-*.csv`. Đọc thời gian,
RSSI, hai đường thu RF, BSSID, địa chỉ IP, gateway và các bộ đếm nguồn,
IPS, PCIe. Giá trị trống là thiếu mẫu. `no_reply` chỉ cho biết không nhận
được phản hồi ping. Bỏ `--ping` nếu muốn chỉ theo dõi thụ động.
Dừng sớm bằng `systemctl --user stop nav-wifi-log`. Không có lệnh ROS
hoặc lệnh đổi cấu hình mạng trong công cụ này.
