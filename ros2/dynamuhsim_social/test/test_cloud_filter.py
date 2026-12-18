"""human_cloud_filter: xóa điểm trong cột đứng quanh track, theo TF cloud -> odom."""
import math

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("sensor_msgs_py")
from dynamuhsim_social.human_cloud_filter import mask_points_near_columns  # noqa: E402


def test_mask_ignores_height_and_uses_transform():
    pts = np.array([[1.0, 0.0, 0.05], [1.0, 0.0, 0.30], [3.0, 0.0, 0.1]])
    # cloud ở base_footprint; robot tại odom (10, 0), quay 90 độ -> điểm (1, 0) base = (10, 1) odom.
    q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    hit = mask_points_near_columns(pts, (10.0, 0.0, 0.0), q, np.array([[10.0, 1.1]]), 0.35)
    assert hit.tolist() == [True, True, False]


def test_mask_empty_inputs():
    assert mask_points_near_columns(np.zeros((0, 3)), (0, 0, 0), (0, 0, 0, 1), np.array([[0.0, 0.0]]), 0.3).size == 0
    assert not mask_points_near_columns(np.ones((2, 3)), (0, 0, 0), (0, 0, 0, 1), np.zeros((0, 2)), 0.3).any()
