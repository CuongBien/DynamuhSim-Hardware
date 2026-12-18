#!/usr/bin/env bash
set -eo pipefail

FIRMWARE_DIR=""
PORT="${DYNAMUHSIM_ESP_PORT:-/dev/dynamuhsim_base}"
BAUD="460800"
DRY_RUN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --firmware-dir)
      FIRMWARE_DIR="$2"
      shift 2
      ;;
    --port)
      PORT="$2"
      shift 2
      ;;
    --baud)
      BAUD="$2"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

if [[ -z "$FIRMWARE_DIR" ]]; then
  SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  FIRMWARE_DIR="$(cd "$SCRIPT_DIR/../firmware" && pwd)"
fi

MANIFEST="$FIRMWARE_DIR/manifest.json"
if [[ ! -f "$MANIFEST" ]]; then
  echo "Firmware manifest not found: $MANIFEST" >&2
  exit 1
fi

readarray -t FLASH_META < <(python3 - "$MANIFEST" "$FIRMWARE_DIR" <<'PY'
import hashlib
import json
import sys
from pathlib import Path

manifest_path = Path(sys.argv[1])
fw_dir = Path(sys.argv[2])
data = json.loads(manifest_path.read_text(encoding="utf-8"))

chip = str(data.get("mcu", "esp32s3"))
flash_mode = str(data.get("flash_mode", "qio"))
flash_freq = str(data.get("flash_freq", "80m"))
flash_size = str(data.get("flash_size", "8MB"))
baud = str(data.get("baud", "460800"))

images = data.get("images") or [{"offset": "0x10000", "file": data.get("binary", "firmware.bin"), "sha256": data.get("sha256", "")}]
pairs = []
for img in images:
    fpath = fw_dir / str(img["file"])
    if not fpath.is_file():
        raise SystemExit(f"Missing firmware file: {fpath}")
    expected_sha = str(img.get("sha256", "")).lower()
    if expected_sha:
        actual_sha = hashlib.sha256(fpath.read_bytes()).hexdigest().lower()
        if actual_sha != expected_sha:
            raise SystemExit(f"SHA-256 mismatch for {fpath.name}: {actual_sha} != {expected_sha}")
    pairs.extend([str(img["offset"]), str(fpath)])

print(chip)
print(flash_mode)
print(flash_freq)
print(flash_size)
print(baud)
for item in pairs:
    print(item)
PY
)

CHIP="${FLASH_META[0]}"
FLASH_MODE="${FLASH_META[1]}"
FLASH_FREQ="${FLASH_META[2]}"
FLASH_SIZE="${FLASH_META[3]}"
MANIFEST_BAUD="${FLASH_META[4]}"
[[ "$BAUD" == "460800" ]] && BAUD="$MANIFEST_BAUD"
FLASH_ARGS=("${FLASH_META[@]:5}")

find_esptool() {
  if [[ -n "${DYNAMUHSIM_ESPTOOL:-}" && -x "${DYNAMUHSIM_ESPTOOL}" ]]; then
    echo "$DYNAMUHSIM_ESPTOOL"
    return 0
  fi
  for candidate in \
    "$(command -v esptool 2>/dev/null || true)" \
    "$(command -v esptool.py 2>/dev/null || true)" \
    "$HOME/.platformio/packages/tool-esptool/esptool" \
    "/opt/dynamuhsim/bin/esptool"; do
    if [[ -n "$candidate" && -x "$candidate" ]]; then
      echo "$candidate"
      return 0
    fi
  done
  return 1
}

ESPTOOL_BIN="$(find_esptool)" || {
  echo "esptool not found (set DYNAMUHSIM_ESPTOOL or install PlatformIO tool-esptool)" >&2
  exit 1
}

CMD=(
  "$ESPTOOL_BIN"
  --chip "$CHIP"
  --port "$PORT"
  --baud "$BAUD"
  --before default-reset
  --after hard-reset
  write-flash -z
  --flash-mode "$FLASH_MODE"
  --flash-freq "$FLASH_FREQ"
  --flash-size "$FLASH_SIZE"
  "${FLASH_ARGS[@]}"
)

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf 'DRY-RUN:'
  printf ' %q' "${CMD[@]}"
  printf '\n'
  exit 0
fi

if [[ ! -e "$PORT" ]]; then
  echo "Serial port not found: $PORT" >&2
  exit 1
fi

if pgrep -f "micro_ros_agent.*${PORT}" >/dev/null 2>&1; then
  echo "micro_ros_agent is still using $PORT; stop robot before flashing" >&2
  exit 1
fi

echo "Flashing ESP32-S3 ($CHIP) on $PORT @ $BAUD..."
exec "${CMD[@]}"
