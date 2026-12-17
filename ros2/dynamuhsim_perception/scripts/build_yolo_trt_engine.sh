#!/usr/bin/env bash
set -euo pipefail

ONNX_PATH="${1:-/home/wina_robot/iot_dev/demo_yolo/yolo26n.onnx}"
ENGINE_PATH="${2:-${HOME}/.dynamuhsim/models/yolo26n_fp16.engine}"
PRECISION="${3:-fp16}"

if [[ ! -f "${ONNX_PATH}" ]]; then
  echo "ONNX file not found: ${ONNX_PATH}" >&2
  exit 1
fi

if ! command -v trtexec >/dev/null 2>&1; then
  echo "trtexec not found on PATH" >&2
  exit 1
fi

mkdir -p "$(dirname "${ENGINE_PATH}")"

FLAGS=(
  "--onnx=${ONNX_PATH}"
  "--saveEngine=${ENGINE_PATH}"
  "--memPoolSize=workspace:2048M"
)
if [[ "${PRECISION}" == "fp16" ]]; then
  FLAGS+=("--fp16")
fi

echo "Building TensorRT engine (${PRECISION}): ${ONNX_PATH} -> ${ENGINE_PATH}"
exec trtexec "${FLAGS[@]}"
