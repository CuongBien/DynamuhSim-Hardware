#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
OUTPUT_DIR="$REPO_ROOT/dist"
INSTALL_BASE="/opt/dynamuhsim/current/ros2_ws/install"
FIRMWARE_ENV="esp32s3_microros"
SKIP_FIRMWARE_BUILD=0
EXISTING_INSTALL=""
BASE_URL=""
VERSION=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --version)
      VERSION="$2"
      shift 2
      ;;
    --output-dir)
      OUTPUT_DIR="$2"
      shift 2
      ;;
    --repo-root)
      REPO_ROOT="$2"
      shift 2
      ;;
    --install-base)
      INSTALL_BASE="$2"
      shift 2
      ;;
    --firmware-env)
      FIRMWARE_ENV="$2"
      shift 2
      ;;
    --skip-firmware-build)
      SKIP_FIRMWARE_BUILD=1
      shift
      ;;
    --existing-install)
      EXISTING_INSTALL="$2"
      shift 2
      ;;
    --base-url)
      BASE_URL="${2%/}"
      shift 2
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

GIT_SHA="$(git -C "$REPO_ROOT" rev-parse --short=12 HEAD 2>/dev/null || echo "unknown")"
if [[ -z "$VERSION" ]]; then
  VERSION="$(git -C "$REPO_ROOT" describe --tags --exact-match 2>/dev/null || echo "v0.0.0-${GIT_SHA}")"
fi

WORK_DIR="$(mktemp -d "/tmp/dynamuhsim-release-${VERSION}-XXXXXX")"
RELEASE_DIR="$WORK_DIR/$VERSION"
CREATED_TEMP_CURRENT=0
cleanup() {
  if [[ "$CREATED_TEMP_CURRENT" -eq 1 && -d "/opt/dynamuhsim/current" && ! -L "/opt/dynamuhsim/current" ]]; then
    rm -rf "/opt/dynamuhsim/current" 2>/dev/null || sudo rm -rf "/opt/dynamuhsim/current" 2>/dev/null || true
    rmdir /opt/dynamuhsim 2>/dev/null || sudo rmdir /opt/dynamuhsim 2>/dev/null || true
  fi
  rm -rf "$WORK_DIR"
}
trap cleanup EXIT

mkdir -p "$RELEASE_DIR/ros2_ws" "$RELEASE_DIR/scripts" "$RELEASE_DIR/firmware" "$OUTPUT_DIR"

if [[ -n "$EXISTING_INSTALL" ]]; then
  cp -a "$EXISTING_INSTALL" "$RELEASE_DIR/ros2_ws/install"
else
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
  source /opt/ros/jazzy/setup.bash
  for overlay in \
    "$HOME/dynamuhsim_uros_agent_ws/install/local_setup.bash" \
    "$HOME/dynamuhsim_agent_ws/install/local_setup.bash"; do
    if [[ -f "$overlay" ]]; then
      source "$overlay"
    fi
  done

  COLCON_BUILD_BASE="$WORK_DIR/colcon_build"
  if [[ ! -e "/opt/dynamuhsim/current" && "$INSTALL_BASE" == "/opt/dynamuhsim/current/ros2_ws/install" ]]; then
    mkdir -p /opt/dynamuhsim/current/ros2_ws/install 2>/dev/null || {
      sudo mkdir -p /opt/dynamuhsim/current/ros2_ws/install
      sudo chown -R "$(id -un):$(id -gn)" /opt/dynamuhsim/current
    }
    CREATED_TEMP_CURRENT=1
    colcon --log-base "$WORK_DIR/colcon_log" build \
      --base-paths "$REPO_ROOT/ros2" \
      --build-base "$COLCON_BUILD_BASE" \
      --install-base "$INSTALL_BASE" \
      --merge-install \
      --cmake-args -DCMAKE_BUILD_TYPE=Release
    cp -a "$INSTALL_BASE" "$RELEASE_DIR/ros2_ws/install"
  else
    STAGE_INSTALL="$WORK_DIR/stage_ros2_install"
    colcon --log-base "$WORK_DIR/colcon_log" build \
      --base-paths "$REPO_ROOT/ros2" \
      --build-base "$COLCON_BUILD_BASE" \
      --install-base "$STAGE_INSTALL" \
      --merge-install \
      --cmake-args -DCMAKE_BUILD_TYPE=Release
    python3 - "$STAGE_INSTALL" "$INSTALL_BASE" <<'PY'
import sys
from pathlib import Path

stage_root = Path(sys.argv[1])
target_prefix = sys.argv[2]
stage_str = str(stage_root)
exts = {".sh", ".bash", ".zsh", ".dsv", ".cmake", ".pc", ".py"}
for file_path in stage_root.rglob("*"):
    if not file_path.is_file() or file_path.is_symlink():
        continue
    if file_path.suffix not in exts:
        continue
    try:
        text = file_path.read_text(encoding="utf-8")
    except UnicodeDecodeError:
        continue
    if stage_str in text:
        file_path.write_text(text.replace(stage_str, target_prefix), encoding="utf-8")
PY
    cp -a "$STAGE_INSTALL" "$RELEASE_DIR/ros2_ws/install"
  fi
fi

# Package scripts
for script_name in start_robot.sh stop_robot.sh healthcheck.sh flash_firmware.sh; do
  cp "$REPO_ROOT/deploy/scripts/$script_name" "$RELEASE_DIR/scripts/$script_name"
  chmod 0755 "$RELEASE_DIR/scripts/$script_name"
done

# Build or collect ESP32-S3 firmware
PIO_BIN="$(command -v pio 2>/dev/null || echo "$HOME/.platformio/penv/bin/pio")"
if [[ "$SKIP_FIRMWARE_BUILD" -eq 0 ]]; then
  if [[ ! -x "$PIO_BIN" ]]; then
    echo "PlatformIO (pio) not found; cannot build firmware" >&2
    exit 1
  fi
  "$PIO_BIN" run -d "$REPO_ROOT" -e "$FIRMWARE_ENV"
fi

PIO_BUILD_DIR="$REPO_ROOT/.pio/build/$FIRMWARE_ENV"
if [[ ! -f "$PIO_BUILD_DIR/firmware.bin" ]]; then
  echo "Missing compiled firmware.bin at $PIO_BUILD_DIR/firmware.bin" >&2
  exit 1
fi

cp "$PIO_BUILD_DIR/firmware.bin" "$RELEASE_DIR/firmware/firmware.bin"
[[ -f "$PIO_BUILD_DIR/bootloader.bin" ]] && cp "$PIO_BUILD_DIR/bootloader.bin" "$RELEASE_DIR/firmware/bootloader.bin"
[[ -f "$PIO_BUILD_DIR/partitions.bin" ]] && cp "$PIO_BUILD_DIR/partitions.bin" "$RELEASE_DIR/firmware/partitions.bin"
BOOT_APP0="$HOME/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin"
[[ -f "$BOOT_APP0" ]] && cp "$BOOT_APP0" "$RELEASE_DIR/firmware/boot_app0.bin"

python3 - "$RELEASE_DIR" "$VERSION" "$GIT_SHA" "$INSTALL_BASE" "$FIRMWARE_ENV" <<'PY'
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

release_dir = Path(sys.argv[1])
version = sys.argv[2]
git_sha = sys.argv[3]
install_base = sys.argv[4]
fw_env = sys.argv[5]

fw_dir = release_dir / "firmware"
offset_map = [
    ("0x0000", "bootloader.bin"),
    ("0x8000", "partitions.bin"),
    ("0xe000", "boot_app0.bin"),
    ("0x10000", "firmware.bin"),
]
images = []
for offset, fname in offset_map:
    fpath = fw_dir / fname
    if fpath.is_file():
        images.append(
            {
                "offset": offset,
                "file": fname,
                "sha256": hashlib.sha256(fpath.read_bytes()).hexdigest().lower(),
                "size": fpath.stat().st_size,
            }
        )

fw_sha = next(item["sha256"] for item in images if item["file"] == "firmware.bin")
fw_manifest = {
    "env": fw_env,
    "board": "esp32-s3-devkitc-1",
    "mcu": "esp32s3",
    "flash_mode": "qio",
    "flash_freq": "80m",
    "flash_size": "8MB",
    "baud": 460800,
    "binary": "firmware.bin",
    "sha256": fw_sha,
    "images": images,
}
(fw_dir / "manifest.json").write_text(json.dumps(fw_manifest, indent=2) + "\n", encoding="utf-8")

manifest = {
    "version": version,
    "git_sha": git_sha,
    "built_at": datetime.now(timezone.utc).replace(microsecond=0).isoformat(),
    "ros_distro": "jazzy",
    "install_base": install_base,
    "firmware": {
        "env": fw_env,
        "binary": "firmware.bin",
        "sha256": fw_sha,
    },
}
(release_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
PY

TAR_NAME="dynamuhsim-${VERSION}-arm64.tar.gz"
TAR_PATH="$OUTPUT_DIR/$TAR_NAME"
tar -C "$WORK_DIR" -czf "$TAR_PATH" "$VERSION"
TAR_SHA="$(sha256sum "$TAR_PATH" | awk '{print $1}')"
printf '%s  %s\n' "$TAR_SHA" "$TAR_NAME" > "${TAR_PATH}.sha256"

TARBALL_URL="${BASE_URL:+$BASE_URL/}$TAR_NAME"
python3 - "$OUTPUT_DIR/release-manifest.json" "$VERSION" "$TARBALL_URL" "$TAR_SHA" "$RELEASE_DIR/manifest.json" <<'PY'
import json
import sys
from pathlib import Path

out_path = Path(sys.argv[1])
version = sys.argv[2]
tarball_url = sys.argv[3]
tar_sha = sys.argv[4]
rel_manifest = json.loads(Path(sys.argv[5]).read_text(encoding="utf-8"))

payload = {
    "version": version,
    "tarball_url": tarball_url,
    "sha256": tar_sha,
    "git_sha": rel_manifest["git_sha"],
    "built_at": rel_manifest["built_at"],
    "firmware_sha256": rel_manifest["firmware"]["sha256"],
}
out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
PY

echo "Built release bundle:"
echo "  tarball:  $TAR_PATH"
echo "  sha256:   ${TAR_PATH}.sha256 ($TAR_SHA)"
echo "  manifest: $OUTPUT_DIR/release-manifest.json"
