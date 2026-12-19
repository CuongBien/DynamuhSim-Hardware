"""Geometry-only measurements in the fixed frame. No RGB, no semantic claims."""

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

# Avoid OpenCV's default worker pool competing with Nav2 on the Jetson CPU.
cv2.setNumThreads(1)


def transform(translation, xyzw):
    q = np.asarray(xyzw, dtype=float)
    if not np.isfinite(translation).all() or not abs(q @ q - 1) < 0.01:
        raise ValueError("Invalid TF")
    return np.asarray(translation, dtype=float), Rotation.from_quat(q)


def combine(parts):
    """Associate two nearby narrow leg segments, preserving a single wide return."""
    pairs = []
    for i, (p, width) in enumerate(parts):
        if width > 0.22:
            continue
        for j in range(i):
            q, other = parts[j]
            if other <= 0.22:
                d = np.linalg.norm(p - q)
                if d < 0.46:
                    pairs.append((d, j, i))
    used, points = set(), []
    for _, i, j in sorted(pairs):
        if i not in used and j not in used:
            points.append((parts[i][0] + parts[j][0]) * 0.5)
            used.update((i, j))
    points.extend(p for i, (p, _) in enumerate(parts) if i not in used)
    return np.asarray(points).reshape(-1, 2)


def depth(image_m, intrinsics, pose, floor_z=0.0, stride=4, dilate=True):
    """Rectified optical depth to metric bird's-eye components above the floor."""
    fx, fy, cx, cy = intrinsics
    if (
        not np.isfinite(intrinsics).all()
        or min(fx, fy) <= 0
        or image_m.ndim != 2
        or not np.isfinite(floor_z)
    ):
        raise ValueError("Invalid depth or camera model")
    im = image_m[::stride, ::stride]
    v, u = np.nonzero(np.isfinite(im) & (im > 0.25) & (im < 5.0))
    if not len(v):
        raise ValueError("No usable depth")
    z = im[v, u]
    xyz = np.stack([(u * stride - cx) * z / fx, (v * stride - cy) * z / fy, z], 1)
    xyz = pose[1].apply(xyz) + pose[0]
    xyz = xyz[(xyz[:, 2] > floor_z + 0.09) & (xyz[:, 2] < floor_z + 1.20)]
    if not len(xyz):
        return np.empty((0, 2))
    # 4 cm XY voxels, suppress isolated speckles, join surfaces over small holes.
    bins = np.floor((xyz[:, :2] - pose[0][:2]) / 0.04).astype(int) + 140
    keep = ((bins >= 0) & (bins < 280)).all(1)
    bins, xyz = bins[keep], xyz[keep]
    index = bins[:, 1] * 280 + bins[:, 0]
    counts = np.bincount(index, minlength=280 * 280).reshape(280, 280)
    mask = (counts >= 3).astype("uint8")
    connected = cv2.dilate(mask, np.ones((3, 3), np.uint8)) if dilate else mask
    _, labels = cv2.connectedComponents(connected)
    ids = labels.ravel()[index] * mask.ravel()[index]
    parts = []
    for label in np.flatnonzero(np.bincount(ids) >= 18):
        if label == 0:
            continue
        g = xyz[ids == label]
        width = np.linalg.norm(np.ptp(g[:, :2], axis=0))
        if 0.04 <= width <= 0.85 and np.ptp(g[:, 2]) >= 0.15:
            parts.append((np.median(g[:, :2], axis=0), width))
    return combine(parts)


def read_depth(msg, info, pose, floor, dilate=True):
    if (
        info is None
        or msg.header.frame_id != info.header.frame_id
        or (msg.width, msg.height) != (info.width, info.height)
        or not msg.width
        or not msg.height
    ):
        raise ValueError("Missing or incompatible depth CameraInfo")
    if msg.encoding not in ("16UC1", "32FC1"):
        raise ValueError("Expected 16UC1 or 32FC1")
    dtype = np.dtype(
        (">" if msg.is_bigendian else "<") + ("u2" if msg.encoding == "16UC1" else "f4")
    )
    if len(msg.data) != msg.height * msg.step or msg.step < msg.width * dtype.itemsize:
        raise ValueError("Invalid depth stride")
    im = np.ndarray(
        (msg.height, msg.width),
        dtype,
        buffer=msg.data,
        strides=(msg.step, dtype.itemsize),
    )
    metres = im.astype("f")
    if msg.encoding == "16UC1":
        metres *= 0.001  # D435i ROS Z16 in millimetres
    p = info.p
    if p[3] or p[7]:
        raise ValueError("Expected a rectified depth stream with zero stereo offset")
    return depth(
        metres,
        (p[0], p[5], p[2], p[6]),
        pose,
        floor,
        dilate=dilate,
    )
