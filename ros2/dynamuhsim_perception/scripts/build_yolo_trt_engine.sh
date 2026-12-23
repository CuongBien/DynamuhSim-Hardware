#!/usr/bin/env bash
# Usage: build_yolo_trt_engine.sh [model.onnx] [output.engine] [fp16|fp32]
set -euo pipefail

ONNX_PATH="${1:-/home/wina_robot/iot_dev/demo_yolo/yolo26n.onnx}"
PRECISION="${3:-fp16}"
ENGINE_PATH="${2:-${HOME}/.dynamuhsim/models/yolo26n_${PRECISION}.engine}"
# FP16 uses NVIDIA ModelOpt AutoCast, because TensorRT 11 takes precision from the ONNX types.
# Install it in a virtual environment (CPU PyTorch is enough) and point CONVERT_PYTHON to it:
#   pip install torch --index-url https://download.pytorch.org/whl/cpu
#   pip install 'nvidia-modelopt[onnx]'
CONVERT_PYTHON="${CONVERT_PYTHON:-python3}"

[[ "${PRECISION}" == fp16 || "${PRECISION}" == fp32 ]] || { echo "Precision must be fp16 or fp32" >&2; exit 1; }
if [[ ! -f "${ONNX_PATH}" ]]; then
  echo "ONNX file not found: ${ONNX_PATH}" >&2
  exit 1
fi

if ! command -v trtexec >/dev/null 2>&1; then
  echo "trtexec not found on PATH" >&2
  exit 1
fi

mkdir -p "$(dirname "${ENGINE_PATH}")"

if [[ "${PRECISION}" == "fp16" ]]; then
  env -u PYTHONPATH "${CONVERT_PYTHON}" -c 'import modelopt.onnx.autocast' 2>/dev/null || {
    echo "Set CONVERT_PYTHON to a Python with nvidia-modelopt[onnx] installed (see the top of this script)." >&2
    exit 1
  }
  FP16_ONNX="${ENGINE_PATH%.engine}.onnx"
  env -u PYTHONPATH "${CONVERT_PYTHON}" -m modelopt.onnx.autocast --onnx_path "${ONNX_PATH}" \
    --output_path "${FP16_ONNX}" --low_precision_type fp16 --keep_io_types
  ONNX_PATH="${FP16_ONNX}"
fi

echo "Building TensorRT engine (${PRECISION}): ${ONNX_PATH} -> ${ENGINE_PATH}"
exec trtexec "--onnx=${ONNX_PATH}" "--saveEngine=${ENGINE_PATH}" --memPoolSize=workspace:1024M
