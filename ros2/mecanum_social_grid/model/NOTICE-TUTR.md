# tutr.onnx

- Architecture: TUTR, "Trajectory Unified Transformer for Pedestrian Trajectory
  Prediction" (ICCV 2023), source pinned at lssiair/TUTR
  655a756af8e961598a1a22a07cb48eb8534c722a.
- Licence: the README of that commit says "This repository is licensed under Apache 2.0.", but the
  repository has no LICENSE file and GitHub detects none (checked 2026-12-24). Ask the authors to add the
  file, and confirm the terms of the training data, before releasing this model publicly.
- Weights: Full52 V1 checkpoint trained by the team (mecanum-social-nav,
  `social_mppi/export_tutr.py`), opset 17, CPU export.
- Contract: ped [1,8,2], neighbours [1,8,8,2], mask [1,8,8] in the target's rotated
  frame (metres, 10 Hz, 8 observed steps) -> paths [1,50,12,2], logits [1,50].
- At load time, scripts/tutr_onnx.py makes the batch dimension dynamic, and FP16 for TensorRT. This file is
  unchanged.
- SHA-256: a73ef3e2cb5625090d8d5c0de4145ddc4bb7e489354a69d76980ea7818c0c15b
