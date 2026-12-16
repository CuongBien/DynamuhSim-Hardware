# DynamuhSim: micro-ROS USB Serial và Jetson

## Trạng thái và giới hạn

Đây là image riêng `esp32s3_microros`, không chạy HTTP/Wi-Fi/control web. Firmware
web mặc định vẫn là `esp32-s3-devkitc-1`. Không có hai nguồn lệnh đồng thời.
Không upload hoặc chạy motor trong quá trình tạo bản tích hợp này.

### Đường truyền IMU đã kiểm tra trên Jetson

Jetson `10.145.89.12` chạy ROS 2 Jazzy. Đường truyền hiện tại là ICM-20948 qua
I²C (`SDA=GPIO16`, `SCL=GPIO17`, 100 kHz) tới ESP32-S3, rồi qua USB-UART ở
115200 baud tới micro-ROS Agent trên Jetson. Agent mở `/dev/dynamuhsim_base`,
trỏ đến `/dev/ttyACM0` tại thời điểm kiểm tra. IP `10.145.89.12` là địa chỉ mạng
của Jetson. Firmware USB không cần cấu hình IP đích.

Ngày 14/12/2026, Jetson nhận `/dynamuhsim/diagnostics` với `agent_connected=true`
và `time_sync=synced`. Firmware đang chạy báo `imu_initialized=false`,
`imu_status=PROBE_NACK_ADDR` và `imu_sample_seq=0`. Topic `/dynamuhsim/imu/data_raw`
có publisher nhưng không có mẫu trong lúc kiểm tra. Bản standalone v3 từng đọc
được accel/gyro ở `0x69`. Nếu lỗi lặp lại, kiểm tra nguồn, GND chung và dây
SDA/SCL tại breakout. Sau khi kiểm tra kết nối vật lý, theo dõi `imu_sample_seq`
tăng và xác nhận có mẫu IMU mới bằng các lệnh ROS ở dưới.

Giữ platform `espressif32@8.0.0`, Arduino core đang có 3.3.12, SparkFun 1.3.2.
Dependency micro_ros_platformio ghim SHA
`cfee17faffaa532363b7151dd13af6a85c69d3c1`. Các repository ROS được builder lấy
theo nhánh distro upstream; ghim dependency wrapper không đóng băng toàn bộ nhánh ROS.

README upstream chưa liệt kê riêng `esp32-s3-devkitc-1` trong bảng supported boards;
không suy tương thích S3 từ dòng esp32dev. Cần build đúng S3 và kiểm tra transport
trên thiết bị. Không hạ/nâng framework của bản web để xử lý tương thích micro-ROS.

## File và cấu hình

- `platformio.ini`: chỉ thêm environment mới, kế thừa board/framework hiện có.
- `microros/src/main.cpp`: task motor, task IMU, ROS state machine, publisher/subscriber.
- `microros/src/control.cpp`, `include/microros/control.h`: policy/mixer open-loop có test.
- `include/microros/config.h`: toàn bộ thông số hiệu chuẩn, giới hạn và tên joint.
- `microros/src/imu_silent.cpp`: tái sử dụng nguyên IMU driver, tắt riêng log chữ của
  translation unit này. Driver bản web không sửa.
- `microros/colcon.meta`: ba publisher, một subscription, history nhỏ, MTU custom 2048
  để DiagnosticArray best-effort không vượt gói mặc định nhỏ.
- `microros/build.py`: helper staging cho đường dẫn project có dấu cách.
- `microros/pio_compat.py`: shim riêng xử lý nested flags và SDK include paths
  của Arduino 3.x khi upstream tạo CMake toolchain; không sửa file dependency.
- `microros/ros_asserts.h`: bật assertions cho ROS library để tránh xung đột
  Jazzy generated hash guards với IDF assert dưới NDEBUG. Không tắt assertions,
  không đổi sdkconfig hoặc watchdog.

Nguồn micro-ROS nằm ngoài `src/`; source filter environment mới chỉ chọn entry mới,
MotorDriver và helper chuẩn hóa hiện có. Main/web/HTTP không lọt vào build mới;
main micro-ROS cũng không lọt vào build web mặc định.

### Bắt buộc đo trước khi cho MOVE

Mặc định `CALIBRATION.confirmed=false`, kích thước/hệ số/giới hạn vận tốc bằng 0:
mọi MOVE bị chặn, diagnostics báo `UNCALIBRATED`.

Trong `include/microros/config.h`, chỉ sửa sau khi xác minh:

- halfLengthM=L, halfWidthM=W: nửa kích thước cơ sở, mét.
- radiusM=r: bán kính lăn bánh, mét.
- wheelRadPerSecAtFullPwm: vận tốc góc trục ra đo được ở duty 255, rad/s,
  theo FL/FR/RL/RR. Không lấy GA25 “280RPM” làm giá trị hiệu chuẩn mặc định.
- maxVx/maxVy: m/s; maxWz: rad/s, giới hạn đã chọn cho robot thật.
- maxPwm: giới hạn duty; mặc định 64/255 là giới hạn phần mềm, không phải RPM.
- confirmed=true chỉ sau khi có đủ số đo; JOINT_NAMES để khớp URDF sau này.

Chưa có encoder/PID nên đây là phép ánh xạ open-loop xấp xỉ, không bảo đảm đạt đúng
vận tốc vật lý. Không gán m/s trực tiếp thành PWM. Mixer dùng động học bánh X,
chuẩn hóa đồng thời bốn đầu ra, invert vẫn chỉ ở MotorDriver. Mapping và invert
FL/RL=true, FR/RR=false lấy từ cấu hình hiện tại, không sao chép hoặc đổi dấu lần hai.

Nếu không thể đo hệ số ở full duty an toàn, giữ MOVE blocked và thực hiện phép đo
có kiểm soát phù hợp; không tự quay bánh hay suy hệ số từ tên motor.

## Kiểm tra Jetson trước (chỉ lệnh đọc)

```bash
uname -m
cat /etc/os-release
printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
ls /opt/ros
command -v ros2
ros2 doctor --report
ls -l /dev/serial/by-id /dev/serial/by-path
lsusb
```

Nếu ROS_DISTRO trống, xác nhận bản cài trong `/opt/ros` rồi source đúng setup.bash.
Không mặc định Jazzy. Native Jetson aarch64 thường báo `aarch64`; Docker dùng tên
kiến trúc `linux/arm64`. Cần xác minh image thực có manifest arm64 trước chạy.

## Build trên máy phát triển

Upstream cần git/cmake/pip và tải/build thư viện ROS bằng colcon. Builder upstream
ghép shell command không quote đường dẫn, trong khi project đang có `Semseter 7`.
Dùng helper tạo bản copy giới hạn tại `/tmp/dynamuhsim-microros` (không chứa secrets),
giữ cache build tại staging. Không cần di chuyển hay sửa project web.

```bash
python3 microros/build.py --distro jazzy
```

Thay `jazzy` bằng distro đã xác nhận (`humble`/`jazzy`/`kilted` được helper hỗ trợ).
Ở checkout không có dấu cách, cũng có thể dùng trực tiếp:

```bash
~/.platformio/penv/bin/pio run -e esp32s3_microros -j 1
```

Nếu thay distro hoặc colcon.meta sau khi đã build thư viện, dùng staging mới, ví dụ
`--stage /tmp/dynamuhsim-microros-humble`; không tái dùng library cache distro cũ.
Helper có timeout 20 phút, không tự clean/rebuild hoặc nạp thiết bị.

### Chọn đúng USB và tự upload sau

Board config hiện đặt ARDUINO_USB_MODE=1. Environment mới bật CDC_ON_BOOT=1, nên
`Serial` là Hardware CDC/JTAG native, không phải mặc định UART0 của bản web.
GPIO19/20 là đường USB nội tại của chip; không đổi dây GPIO motor/I²C.

`USE_UART0=false` là lựa chọn build native USB; nếu cắm vào cầu USB-UART sẵn có
trên board, xác nhận cổng thật và đổi `USE_UART0=true` để dùng `Serial0`.
Không tự thêm UART ngoài hoặc đoán đầu nối chỉ từ tên board.

```bash
~/.platformio/penv/bin/pio device list
```

Chọn cổng thực hoặc `/dev/serial/by-id/...`; không dùng nguyên placeholder trong lệnh.
Ví dụ nhập cổng bằng zsh, rồi **người dùng tự upload**:

```zsh
read 'ESP_PORT?Cổng ESP32 thực tế: '
python3 microros/build.py --distro jazzy --upload --port "$ESP_PORT"
```

Không mở Serial Monitor trên stream Agent. Không có log chữ runtime trên stream;
diagnostics đi qua ROS. Boot-ROM có thể phát byte console trước khi ứng dụng chạy,
không coi đó là diagnostics của bản ROS. Không sửa eFuse để tắt boot log.

## Agent trên Jetson: chọn một cách

Không cài hay khởi chạy tự động bởi Codex. Thực hiện sau khi xác minh distro/OS.

### Docker, chỉ khi image có arm64

```bash
docker buildx imagetools inspect "microros/micro-ros-agent:$ROS_DISTRO"
```

Chỉ tiếp tục nếu có `linux/arm64`; nếu không, build Agent từ source thay vì giả định
image chạy được. Đặt `ESP_PORT` bằng cổng thật trên Jetson; ROS_DOMAIN_ID giống các
node Jetson đang dùng (thường 0 nếu chưa đặt, cần kiểm tra).
Client hiện dùng domain mặc định 0; nếu hệ thống dùng domain khác, cấu hình cùng
domain ở init options của bản micro-ROS trước khi build, không chỉ đổi Agent.

```bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
docker run --rm -it --platform linux/arm64 --net=host --ipc=host \
  -e ROS_DOMAIN_ID --device "$ESP_PORT:/dev/ttyESP" \
  "microros/micro-ros-agent:$ROS_DISTRO" serial --dev /dev/ttyESP -b 115200 -v4
```

Cổng có thể đổi sau reset/flash; restart container khi device mapping thay đổi.
Một Agent sở hữu một cổng; không chạy monitor/Agent khác cùng cổng.

### Agent từ source theo distro đã xác nhận

Mở shell đã source ROS đúng distro, tạo workspace riêng trên Jetson:

```bash
mkdir -p ~/dynamuhsim_agent_ws/src
cd ~/dynamuhsim_agent_ws
git clone -b "$ROS_DISTRO" https://github.com/micro-ROS/micro-ROS-Agent.git src/micro-ROS-Agent
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select micro_ros_agent
source install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev "$ESP_PORT" -b 115200 -v4
```

Cần các công cụ colcon/rosdep và dependency tương ứng OS; kiểm tra rosdep đã init
trước khi dùng. Không thay workspace Nav2/ROS project đang chạy. Nếu không mở được
cổng, kiểm tra owner/group và chương trình đang giữ cổng; không chmod toàn bộ `/dev`.

## Topic, QoS và kiểm tra trước khi quay bánh

Node `/dynamuhsim/dynamuhsim_base`:

| Topic | Kiểu | Hành vi |
|---|---|---|
| `/dynamuhsim/cmd_vel` | geometry_msgs/msg/Twist | Best effort, volatile, KEEP_LAST depth 1 |
| `/dynamuhsim/imu/data_raw` | sensor_msgs/msg/Imu | Best effort; chỉ mẫu mới, hợp lệ và đã sync thời gian |
| `/dynamuhsim/joint_states` | sensor_msgs/msg/JointState | Có publisher nhưng chưa publish khi encoder unavailable |
| `/dynamuhsim/diagnostics` | diagnostic_msgs/msg/DiagnosticArray | Best effort khoảng 1 Hz, buffer cố định |

Encoder chưa được khởi tạo, không có position/velocity/RPM giả. Diagnostics luôn
báo unavailable. Từ kế, odometry, PID và orientation không tích hợp ở lượt này.
Imu dùng frame_id=imu_link, gyro °/s đổi sang rad/s một lần, accel m/s²;
orientation_covariance[0]=-1, covariance còn lại 0 nghĩa unknown, không phải số đo
chính xác. Stamp lấy epoch Agent trừ tuổi mẫu trên ESP32; không dùng millis làm
Unix time. Khi chưa sync: không publish IMU; diagnostics báo UNSYNCED, stamp zero.
Polling cảm biến 20 ms; publish tối đa 20 Hz, lấy mẫu mới nhất chưa công bố để
chừa băng thông cho diagnostics ở UART 115200 (Imu khoảng 320+ byte mỗi mẫu).
Diagnostics mất cùng Agent: Jetson phải xem việc topic ngừng cập nhật là mất
kết nối, không thể nhận một gói “agent_connected=false” qua Agent đã chết.

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /dynamuhsim/cmd_vel --verbose
ros2 topic echo /dynamuhsim/diagnostics --qos-reliability best_effort
ros2 topic echo /dynamuhsim/imu/data_raw --qos-reliability best_effort
ros2 topic hz /dynamuhsim/imu/data_raw
```

CLI ROS từng distro có thể khác option của `topic hz`; kiểm tra `ros2 topic hz --help`
nếu không nhận QoS option. Subscriber diagnostics/sensor phải yêu cầu best_effort;
request reliable không tương thích publisher best_effort. Command publisher reliable
có thể kết nối best_effort subscriber nhưng không tạo bảo đảm reliable ở ESP32.
Giữ đúng một publisher điều khiển (hoặc một mux đã kiểm tra trên Jetson); không
chạy song song Nav2/teleop thử nghiệm vào cùng topic khi chưa phân quyền nguồn lệnh.

## PBL6: xử lý IMU mất phản hồi sau khi cấp nguồn

### Dấu hiệu và kết quả đã ghi

Trên PBL6, Agent và encoder có thể hoạt động trong lúc IMU chưa khởi tạo.
Ở lượt bật nguội thành công ngày 15/12/2026, ESP32 ghi mẫu đầu tiên sau
`1496 ms`, Jetson nhận 1.000 mẫu trong 60 giây và bridge báo `LIVE`.
Ở lượt lỗi cùng bản firmware, `imu_status=PROBE_NACK_ADDR`, bộ đếm
mẫu là `0` và cả hai địa chỉ trả mã Wire `2`. Lỗi xuất hiện trước khi xác
nhận `WHO_AM_I`. Hiện tượng chưa được xác nhận là đã khắc phục ổn định.

Bản chẩn đoán đã xác minh trên flash là environment `esp32s3_microros`,
SHA-256 `70e61d444e4fef61fd479cce8fab0dae1c3f0df44eae93a1659beefdc9aa668f`.
Hãy ghi lại SHA-256 của image thực tế nếu thay bản. Diagnostics IMU được
gửi trong `/dynamuhsim/diagnostics` khoảng một lần mỗi giây qua micro-ROS.

| Trường | Cách đọc |
|---|---|
| `imu_startup` | `n` là số lượt mở bus. `sda/scl` là mức đọc tại GPIO trước phục hồi bus. `probe` và `id` lần lượt ứng với `0x68/0x69`. Probe `0` là ACK, `2` là nhóm NACK theo ánh xạ Wire ESP32. `id=234` là `0xEA`. `begin/cfg` là mã SparkFun lúc bắt đầu và sau khi ổn định. `-1` nghĩa là chưa có kết quả ở bước đó. `first` giữ lỗi khởi tạo đầu tiên đã ghi trong lần boot. |
| `imu_first_sample_ms` | Thời điểm mẫu hợp lệ đầu tiên tính từ boot ESP32. Giá trị `-1` nghĩa là chưa có mẫu. Thời gian này có thể khác thời gian Jetson thấy mẫu đầu tiên do Agent cần kết nối lại. |
| `imu_i2c_detail` | Có trên bản build sửa phục hồi Wire. `bank/ptr/rx` là mã gửi chọn bank, mã chuẩn bị repeated START và số byte Wire báo nhận, theo thứ tự `0x68/0x69`. `-1` nghĩa là chưa thực hiện. `ptr=0` chỉ xác nhận Wire đã chuẩn bị giao dịch. `read/code` giữ pha và mã lỗi đọc mẫu gần nhất kể từ boot, kể cả sau khi hồi phục. `read=axes code=-1` là mẫu có giá trị không hữu hạn, chưa có mã lỗi từ thư viện. |

Bản build sửa phục hồi Wire phân biệt `I2C_BEGIN_FAIL` và `I2C_END_FAIL`.
Nếu teardown thất bại, lần thử kế tiếp làm lại teardown trước khi cấu hình
chân hoặc mở bus. Nhịp thử lại vẫn là 2 giây.

### Xử lý theo kết quả trên robot

1. **Giữ Manual khóa và ngắt nguồn công suất động cơ.** Nếu đang thấy lỗi và
   có dụng cụ, ghi VCC–GND tại breakout và dạng sóng SDA/SCL trước khi reset
   hoặc đổi dây. Nếu chưa có dụng cụ, tắt mọi nguồn tới ESP32 và IMU rồi
   kiểm tra, cắm chắc lại VCC, GND chung, SDA GPIO16 và SCL GPIO17 đúng chỗ
   hiện tại. Ghi rõ USB có thể cấp nguồn cho ESP32 hay không. Đối chiếu sơ
   đồ breakout trước khi đổi điện áp, jumper hoặc chân. [Sơ đồ robot](../DynamuhSim_Tang1_SoDoNoiChan.md) · [Datasheet ICM-20948](https://www.invensense.tdk.com/en-us/products/9-axis/icm-20948)
2. **Phân biệt nguồn, đường bus và khởi tạo.** Đo ngay tại breakout khi cấp
   nguồn, gồm VCC so với GND của breakout và SDA/SCL trong các lượt dò
   `0x68`, `0x69`. Mức nghỉ cao do ESP32 đọc được chưa xác nhận điện áp
   hay đường dây phía module. [Đặc tả I²C của NXP](https://www.nxp.com/docs/en/user-guide/UM10204.pdf)

   | Quan sát | Việc tiếp theo |
   |---|---|
   | VCC thiếu, sụt hoặc lên không ổn định | Sửa nguồn, giắc nguồn hoặc GND. Đo lại tại breakout sau khi sửa. |
   | Xung có ở ESP32 nhưng không tới breakout, hoặc đường bị giữ thấp | Kiểm tra dây, giắc, mức logic và pull-up theo sơ đồ module. |
   | Xung tới breakout, nguồn đúng nhưng cả hai địa chỉ thiếu ACK | Đối chiếu cấu hình I²C và AD0 theo đúng model. Thử chéo một breakout tương thích đã biết hoạt động, giữ firmware và bộ dây để so sánh. |
   | Có ACK nhưng không đọc được `WHO_AM_I=0xEA` | Lưu giao dịch chọn bank 0 và đọc `WHO_AM_I`, rồi đối chiếu với trạng thái `WHOAMI_*` trước khi sửa driver. |
   | `WHO_AM_I=0xEA` nhưng không khởi tạo | Dùng `begin/cfg` và trạng thái `SETTLE_*` để khoanh vùng bước cấu hình. |

   Log standalone lưu trong `imu_standalone.zip` có một lượt cả Wire lẫn I²C
   phần mềm đều không nhận ACK, và một lượt khác đọc được ở `0x69`.
   README đó ghi module thử không đưa chân nCS ra ngoài. Nếu module gắn
   hiện tại đúng loại này, không thêm dây nCS theo sơ đồ tổng quát.

3. **Chỉ thay một yếu tố mỗi lượt.** Ghi model breakout, đường cấp nguồn kể cả
   USB, thay đổi cụ thể, kết quả dò và SHA-256 firmware. Nạp image khác khi
   phép đo hoặc test hồi quy chỉ ra thay đổi firmware cần thiết và có xác
   nhận nạp riêng. Không dùng thao tác RESET hoặc nạp lại làm bước bật máy thường ngày.

### Xác nhận dùng được qua các lần bật nguội

Giữ Jetson chạy để ghi nhận lần cấp nguồn lại cho ESP32 và IMU. Ngắt đủ các
đường cấp cho cả hai thiết bị, kể cả USB nếu còn cấp nguồn. Xác nhận mất nguồn
bằng VCC tại breakout về 0 V hoặc bằng sơ đồ đường cấp đã kiểm chứng. Khi cấp
lại, để firmware tự chạy. Ghi riêng kết quả reset ESP32 nếu có, vì thao tác đó
có thể giữ nguồn IMU.

Sau mỗi lần cấp lại, mở hai terminal trên Jetson để kiểm tra. Mở bộ ghi
diagnostics trước khi cấp nguồn khi cần ghi lại diễn tiến khởi tạo.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /dynamuhsim/diagnostics --qos-reliability best_effort
```

```bash
source /opt/ros/jazzy/setup.bash
timeout 70s ros2 topic hz /dynamuhsim/imu/data_raw
```

Ghi mỗi lượt theo mẫu dưới đây. Theo dõi ít nhất 60 giây **từ mẫu ROS đầu
tiên** và kiểm tra bridge hoặc Web/App báo IMU `LIVE`.

| Lượt | Cách xác nhận mất nguồn, trạng thái USB | `imu_first_sample_ms` | `imu_initialized` / `imu_status` | Sequence đầu → cuối | ROS liên tục ≥60 s và bridge `LIVE` |
|---|---|---:|---|---|---|
| 1–5 | | | | | |

Chỉ xác nhận đã sửa ổn định sau **5 lượt bật nguội liên tiếp**, mỗi lượt
`imu_initialized=true`, `imu_status=OK`, sequence tăng, Jetson có mẫu mới
liên tục và bridge `LIVE`. Nếu một lượt lỗi, giữ trạng thái lỗi để đo theo
bảng trên. Tiếp tục khóa Manual đến khi đạt đủ các điều kiện.

## Quy trình thử điều khiển có kiểm soát

1. Giữ calibration mặc định: kiểm tra node, diagnostics và IMU trước; MOVE bị chặn.
2. Chỉ sau đo/điền đủ calibration, xác minh bánh X, nguồn/GND/logic phù hợp, kê bánh
   khỏi sàn và có công tắc ngắt nguồn mới thử motion. Không tự giả định an toàn điện.
3. Khi Agent vừa nối/reconnect, gửi zero để mở chốt local. Đây không phải lệnh MOVE:

```bash
ros2 topic pub --once /dynamuhsim/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

Ví dụ dưới chỉ dùng sau khi giới hạn đã cấu hình cho phép 0.02 m/s; nếu không,
thay bằng vận tốc thấp đã xác nhận. Người dùng tự chạy, Codex không phát lệnh này:

```bash
ros2 topic pub -r 10 --qos-reliability best_effort /dynamuhsim/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.02, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

Ctrl+C publisher: PWM phải về 0 khi hết lease **300 ms** cộng chu kỳ motor 5 ms.
Gửi zero như trên để STOP và mở chốt trước lần MOVE mới. Thử dừng Agent/rút USB:
STOP phải hoạt động độc lập executor/I²C; sau reconnect phải gửi zero mới.

Motor task priority 4, chu kỳ 5 ms; callback chỉ kiểm tra/ghi mailbox, không GPIO,
Serial hay cấp phát. Agent ping hữu hạn, lỗi ROS → STOP → cleanup → backoff 500 ms.
Cleanup lỗi giữ FAULT/STOP và cần reboot, không cấp phát lặp gây leak. IMU lỗi
không khóa PWM. Thay đổi generation/session web không liên quan bản ROS riêng.

Queue ứng dụng/RMW depth 1, volatile, client key mới mỗi connection và xóa mailbox
khi reconnect. Twist **không có timestamp**: thời hạn 300 ms tính từ lúc nhận không
chứng minh lệnh vừa được tạo ở Jetson. Không có bảo đảm tuyệt đối chống gói cũ đang
trên đường truyền; không dùng nguồn command bị backlog, cần zero mới sau reconnect.
Không subscribe TwistStamped cùng topic. Nếu Nav2 dùng TwistStamped, cần adapter
Jetson riêng đã kiểm tra tuổi lệnh; lượt này không sửa Nav2 hoặc tự tạo adapter.

## Quay lại firmware web

Dừng Agent/monitor trước khi upload. Tại project gốc:

```bash
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1 -t upload
```

Backend/web và secrets vẫn như trước. Nạp micro-ROS thay binary trên cùng ESP32;
muốn dùng lại web phải nạp lại binary web, không chạy đồng thời hai image.

## Nguồn chính thức đã đối chiếu

- [micro_ros_platformio, cấu hình distro/transport và board](https://github.com/micro-ROS/micro_ros_platformio)
- [Build script upstream, lưu ý đường dẫn](https://github.com/micro-ROS/micro_ros_platformio/blob/cfee17faffaa532363b7151dd13af6a85c69d3c1/microros_utils/library_builder.py)
- [Arduino-ESP32 USB CDC](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html)
- [micro-ROS Agent](https://github.com/micro-ROS/micro-ROS-Agent)
- [QoS và timeout micro-ROS](https://github.com/micro-ROS/micro-ROS.github.io/blob/master/_docs/tutorials/programming_rcl_rclc/qos/QoS.md)
