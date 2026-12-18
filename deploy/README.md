# DynamuhSim Atomic OTA Deploy & Firmware Auto-Update

## Cấu trúc thư mục chuẩn trên Jetson (`/opt/dynamuhsim`)

```text
/opt/dynamuhsim/
├── current -> /opt/dynamuhsim/releases/v0.9.3   # Symlink bất biến trỏ tới bản đang chạy
├── releases/
│   └── v0.9.3/
│       ├── ros2_ws/install/                     # colcon --merge-install --install-base /opt/dynamuhsim/current/ros2_ws/install
│       ├── scripts/                             # start_robot.sh, stop_robot.sh, healthcheck.sh, flash_firmware.sh
│       ├── firmware/                            # firmware.bin, bootloader.bin, partitions.bin, boot_app0.bin, manifest.json
│       └── manifest.json
├── state/
│   ├── state.json                               # current_version, previous_version, firmware_sha256, status
│   ├── blocked_versions.json                    # Chặn tự update lại bản vừa rollback/lỗi
│   └── updater_config.json                      # Tùy chọn manifest_url / github_repo / start_cmd / stop_cmd
├── tmp/                                         # Chỗ tải .tar.gz và verify sha256 trước khi giải nén
└── bin/
    └── updater.py                               # CLI / systemd timer thực thi update & rollback
```

## Lệnh vận hành nhanh

```bash
# Kiểm tra trạng thái hiện tại
python3 /opt/dynamuhsim/bin/updater.py status

# Kiểm tra bản phát hành mới từ GitHub Releases hoặc HTTP manifest
python3 /opt/dynamuhsim/bin/updater.py check

# Chạy update (nếu firmware_sha256 đổi mới flash ESP32-S3, healthcheck fail sẽ tự rollback + block bản lỗi)
python3 /opt/dynamuhsim/bin/updater.py update

# Cài từ URL nội bộ / HTTP server dự phòng
python3 /opt/dynamuhsim/bin/updater.py update --manifest-url http://192.168.1.10:8080/release-manifest.json

# Rollback thủ công về previous_version
python3 /opt/dynamuhsim/bin/updater.py rollback --reason "manual check"

# Bỏ chặn một version đã từng rollback để thử lại
python3 /opt/dynamuhsim/bin/updater.py unblock v0.9.4
```

## Build release bundle chuẩn colcon prefix

```bash
bash deploy/scripts/build_release.sh --version v0.9.4
```

`build_release.sh` dùng `--install-base /opt/dynamuhsim/current/ros2_ws/install --merge-install -DCMAKE_BUILD_TYPE=Release` để mọi `local_setup.bash` luôn trỏ đúng qua symlink `/opt/dynamuhsim/current` sau mỗi lần Atomic Symlink Swap.
