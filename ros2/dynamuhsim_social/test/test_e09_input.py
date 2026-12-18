"""Chuyển detection E09.3 -> mảng Tracker: lọc và bù tâm thân."""
from types import SimpleNamespace as NS

import numpy as np

from dynamuhsim_social.e09_input import E09InputParams, apply_torso_offset, detections_to_arrays


def det(x, y, z=1.0, depth=2.0, samples=50, conf=0.8, has_odom=True):
    return NS(has_odom_pose=has_odom, position_odom=NS(x=x, y=y, z=z), depth_m=depth,
              valid_depth_samples=samples, confidence=conf)


def test_filters_invalid_detections():
    p = E09InputParams(torso_offset=0.0)
    dets = [
        det(2.0, 0.0),                     # giữ
        det(2.0, 0.0, has_odom=False),     # chưa có pose odom
        det(2.0, 0.0, samples=5),          # quá ít pixel depth
        det(2.0, 0.0, depth=0.2),          # quá gần
        det(2.0, 0.0, depth=7.0),          # quá xa
        det(2.0, 0.0, z=0.05),             # tâm thân sát sàn: không phải người
        det(float("nan"), 0.0),
    ]
    pos, rng, conf = detections_to_arrays(dets, p)
    assert pos.shape == (1, 2) and np.allclose(pos[0], [2.0, 0.0])
    assert np.allclose(rng, [2.0]) and np.allclose(conf, [0.8])


def test_torso_offset_pushes_away_from_camera():
    p = E09InputParams(torso_offset=0.12)
    pos, _, _ = detections_to_arrays([det(2.0, 0.0), det(0.0, 3.0)], p, camera_origin_xy=(0.0, 0.0))
    assert np.allclose(pos, [[2.12, 0.0], [0.0, 3.12]])


def test_no_camera_origin_skips_offset_and_empty_input_is_safe():
    p = E09InputParams(torso_offset=0.12)
    pos, _, _ = detections_to_arrays([det(2.0, 1.0)], p, camera_origin_xy=None)
    assert np.allclose(pos, [[2.0, 1.0]])
    pos, rng, conf = detections_to_arrays([], p, camera_origin_xy=(0.0, 0.0))
    assert pos.shape == (0, 2) and rng.shape == (0,) and conf.shape == (0,)
    assert apply_torso_offset(np.zeros((0, 2)), (0.0, 0.0), 0.12).shape == (0, 2)
