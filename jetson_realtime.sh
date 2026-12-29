#!/usr/bin/env bash
# Khoá xung Jetson ở mức cao nhất để chu kỳ điều khiển đều. Không tự chạy, mất tác dụng khi khởi động lại.
#   bash jetson_realtime.sh status   xem xung, nhiệt độ, công suất. Không cần quyền root
#   bash jetson_realtime.sh on       lưu trạng thái hiện tại rồi khoá xung (sudo)
#   bash jetson_realtime.sh off      trả lại trạng thái đã lưu (sudo)
# Xung cao tốn điện và nóng hơn. Ngày 20/12/2026 máy từng tự khởi động lại khi ở MAXN_SUPER, chưa rõ nguyên nhân, xem
# docs/diagnostics/2026-12-20-jetson-reset.md. Nếu máy lại tự khởi động lại, dùng "off" và báo lại.
set -euo pipefail
saved="${XDG_STATE_HOME:-$HOME/.local/state}/dynamuhsim/clocks-before.conf"

locked() {
  local f
  for f in /sys/devices/system/cpu/cpu[0-9]*/cpufreq; do
    [[ "$(<"$f/scaling_min_freq")" == "$(<"$f/cpuinfo_max_freq")" ]] || return 1
  done
}

status() {
  local z hottest=0 t
  echo "Chế độ nguồn: $(nvpmodel -q 2>/dev/null | sed -n 's/^NV Power Mode: //p')"
  echo "CPU: $(($(</sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq) / 1000)) MHz, cao nhất $(($(</sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq) / 1000)) MHz"
  for z in /sys/class/devfreq/*.gpu; do [[ -r "$z/cur_freq" ]] && echo "GPU: $(($(<"$z/cur_freq") / 1000000)) MHz, cao nhất $(($(<"$z/max_freq") / 1000000)) MHz"; done
  for z in /sys/class/thermal/thermal_zone*/temp; do t="$(cat "$z" 2>/dev/null || echo 0)"; if ((t > hottest)); then hottest=$t; fi; done
  echo "Nóng nhất: $((hottest / 1000)) °C"
  if locked; then echo "Xung CPU: đã khoá ở mức cao nhất"; else echo "Xung CPU: chưa khoá"; fi
}

case "${1:-status}" in
  status) status ;;
  on)
    if locked; then status; exit 0; fi
    mkdir -p "$(dirname "$saved")"
    # jetson_clocks refuses to overwrite a stored state, and the first one is the one to go back to.
    [[ -f "$saved" ]] || sudo jetson_clocks --store "$saved"
    sudo jetson_clocks
    status ;;
  off)
    [[ -f "$saved" ]] || { echo "Chưa có trạng thái đã lưu. Khởi động lại máy để về mặc định." >&2; exit 1; }
    sudo jetson_clocks --restore "$saved"
    sudo rm -f "$saved"
    status ;;
  *) echo "Dùng: bash jetson_realtime.sh status|on|off" >&2; exit 2 ;;
esac
