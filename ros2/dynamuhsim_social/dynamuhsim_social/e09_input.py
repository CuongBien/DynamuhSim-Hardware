"""Chuyển detection người của E09.3 (dynamuhsim_perception_msgs/HumanDetectionArray) thành mảng cho Tracker.

Thuần numpy (không phụ thuộc ROS) để unit test được. Thay cho person_detector của AI4Robotics: robot dùng
YOLO26n TensorRT của E09.3, không chạy thêm detector thứ hai trên GPU.

E09 lấy median depth vùng thân giữa nên điểm đo nằm trên BỀ MẶT TRƯỚC của thân người. Bù tâm thân giống
AI4Robotics (depth_utils.apply_torso_offset): đẩy điểm ra xa camera một đoạn `torso_offset` theo phương ngang.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class E09InputParams:
    min_valid_samples: int = 12     # số pixel depth hợp lệ tối thiểu của E09 (valid_depth_samples)
    min_range: float = 0.4          # m, depth_m của E09
    max_range: float = 6.0
    min_height: float = 0.2         # z tâm thân trong odom (odom có z = 0 ở mặt sàn)
    max_height: float = 2.0
    min_confidence: float = 0.0     # E09 đã lọc theo ngưỡng của nó; để 0 là nhận hết
    torso_offset: float = 0.12      # m; 0 = tắt bù tâm thân


def apply_torso_offset(points_xy: np.ndarray, origin_xy, offset: float) -> np.ndarray:
    """p <- p + offset * (p - origin) / ||p - origin|| trên mặt phẳng ngang. An toàn với mảng rỗng."""
    pts = np.asarray(points_xy, dtype=float).reshape(-1, 2).copy()
    if pts.size == 0 or offset == 0.0 or origin_xy is None:
        return pts
    ray = pts - np.asarray(origin_xy, dtype=float).reshape(1, 2)
    norm = np.linalg.norm(ray, axis=1, keepdims=True)
    safe = norm > 1e-6
    unit = np.where(safe, ray / np.where(safe, norm, 1.0), 0.0)
    return pts + float(offset) * unit


def detections_to_arrays(detections, params: E09InputParams, camera_origin_xy=None):
    """detections: iterable các HumanDetection (hoặc object có cùng trường).

    Trả (positions [N, 2] odom, ranges [N], confidences [N]) sau khi lọc. camera_origin_xy = vị trí camera trong
    odom tại stamp của ảnh; None thì bỏ bù tâm thân (không tra được TF).
    """
    pos, rng, conf = [], [], []
    for d in detections:
        if not bool(d.has_odom_pose):
            continue
        if int(d.valid_depth_samples) < params.min_valid_samples:
            continue
        r = float(d.depth_m)
        if not (np.isfinite(r) and params.min_range <= r <= params.max_range):
            continue
        p = d.position_odom
        if not all(np.isfinite(v) for v in (p.x, p.y, p.z)):
            continue
        if not (params.min_height <= float(p.z) <= params.max_height):
            continue
        c = float(d.confidence)
        if c < params.min_confidence:
            continue
        pos.append((float(p.x), float(p.y)))
        rng.append(r)
        conf.append(c)
    positions = np.asarray(pos, dtype=float).reshape(-1, 2)
    positions = apply_torso_offset(positions, camera_origin_xy, params.torso_offset)
    return positions, np.asarray(rng, dtype=float), np.asarray(conf, dtype=float)
