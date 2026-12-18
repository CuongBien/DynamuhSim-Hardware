#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
OTA_ROOT="${DYNAMUHSIM_OTA_ROOT:-/opt/dynamuhsim}"
INSTALL_SYSTEMD=0
TARBALL=""
VERSION=""
ENABLE_TIMER=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --root)
      OTA_ROOT="$2"
      shift 2
      ;;
    --tarball)
      TARBALL="$2"
      shift 2
      ;;
    --version)
      VERSION="$2"
      shift 2
      ;;
    --install-systemd)
      INSTALL_SYSTEMD=1
      shift
      ;;
    --enable-timer)
      ENABLE_TIMER=1
      shift
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

run_priv() {
  if [[ -w "$(dirname "$OTA_ROOT")" ]] || [[ -w "$OTA_ROOT" ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

OWNER_USER="$(id -un)"
OWNER_GROUP="$(id -gn)"

if [[ ! -d "$OTA_ROOT" ]]; then
  run_priv mkdir -p "$OTA_ROOT"
fi
if [[ ! -w "$OTA_ROOT" ]]; then
  run_priv chown "$OWNER_USER:$OWNER_GROUP" "$OTA_ROOT"
fi

mkdir -p "$OTA_ROOT/releases" "$OTA_ROOT/state" "$OTA_ROOT/tmp" "$OTA_ROOT/bin"
cp "$REPO_ROOT/deploy/ota/updater.py" "$OTA_ROOT/bin/updater.py"
chmod 0755 "$OTA_ROOT/bin/updater.py"

if [[ -n "$TARBALL" ]]; then
  if [[ -z "$VERSION" ]]; then
    echo "--version is required when --tarball is provided" >&2
    exit 2
  fi
  python3 "$OTA_ROOT/bin/updater.py" --root "$OTA_ROOT" update \
    --tarball "$TARBALL" \
    --version "$VERSION" \
    --skip-firmware \
    --force
else
  python3 "$OTA_ROOT/bin/updater.py" --root "$OTA_ROOT" status >/dev/null
fi

if [[ "$INSTALL_SYSTEMD" -eq 1 ]]; then
  sudo cp "$REPO_ROOT/deploy/systemd/dynamuhsim-robot.service" /etc/systemd/system/
  sudo cp "$REPO_ROOT/deploy/systemd/dynamuhsim-updater.service" /etc/systemd/system/
  sudo cp "$REPO_ROOT/deploy/systemd/dynamuhsim-updater.timer" /etc/systemd/system/
  sudo systemctl daemon-reload
  if [[ "$ENABLE_TIMER" -eq 1 ]]; then
    sudo systemctl enable --now dynamuhsim-updater.timer
  fi
fi

echo "Initialized $OTA_ROOT"
