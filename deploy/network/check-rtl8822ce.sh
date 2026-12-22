#!/usr/bin/env bash
# Read-only check for the Jetson RTL8822CE. Never unload the active WLAN driver.
set -euo pipefail
iface=${1:-wlP1p1s0}
[[ $iface =~ ^[[:alnum:]_-]+$ ]] || { echo 'Invalid interface' >&2; exit 2; }
device=$(readlink -e "/sys/class/net/$iface/device") || { echo "No PCI device for $iface" >&2; exit 2; }
if [[ $(cat "$device/vendor") != 0x10ec || $(cat "$device/device") != 0xc822 ||
      $(basename "$(readlink -f "$device/driver/module")") != rtl8822ce ]]; then
    echo "Expected Realtek 10ec:c822 and module rtl8822ce on $iface" >&2
    exit 2
fi
profile="$(dirname -- "$0")/90-dynamuhsim-rtl8822ce.conf"
modinfo -p rtl8822ce | grep '^rtw_ips_mode:'
echo 'Proposed module options (dry run only):'
modprobe -C "$profile" --dry-run --show-depends rtl8822ce | grep -E '/rtl8822ce\.ko.*rtw_ips_mode=0( |$)'
echo 'Current module options for next load:'
modprobe --dry-run --show-depends rtl8822ce | grep '/rtl8822ce\.ko'
echo "Running rtw_ips_mode=$(cat /sys/module/rtl8822ce/parameters/rtw_ips_mode)"
ps="/proc/net/rtl88x2ce/$iface/ps_info"
if [[ -r $ps ]]; then grep -E 'IPS (mode|enter count)' "$ps"; fi
port=$(dirname "$device")
for counter in "$port"/aer_rootport_total_err_*; do
    if [[ -r $counter ]]; then echo "${counter##*/}=$(cat "$counter")"; fi
done
iw dev "$iface" link | grep -E 'Connected to|Not connected|signal:|freq:'
