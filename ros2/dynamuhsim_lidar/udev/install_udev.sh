#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sudo cp "${SCRIPT_DIR}/99-ydlidar.rules" /etc/udev/rules.d/99-ydlidar.rules
sudo cp "${SCRIPT_DIR}/99-rplidar.rules" /etc/udev/rules.d/99-rplidar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed /etc/udev/rules.d/99-ydlidar.rules and 99-rplidar.rules. Check: ls -l /dev/rplidar /dev/ydlidar"
