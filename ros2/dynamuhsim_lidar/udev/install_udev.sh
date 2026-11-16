#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sudo cp "${SCRIPT_DIR}/99-ydlidar.rules" /etc/udev/rules.d/99-ydlidar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed /etc/udev/rules.d/99-ydlidar.rules. Replug YDLIDAR X3 or check: ls -l /dev/ydlidar"
