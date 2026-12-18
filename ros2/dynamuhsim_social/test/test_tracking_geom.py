# Ported from AI4Robotics@62cee62:ros/social_nav/test/test_tracking_geom.py
import numpy as np

from dynamuhsim_social.geom import cluster_scan, mask_scan_near, quat_to_matrix, transform_points, yaw_from_quat
from dynamuhsim_social.tracking import Tracker, TrackerParams


def test_quat_yaw_roundtrip():
    yaw = 0.8
    q = (0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2))
    assert np.isclose(yaw_from_quat(*q), yaw)
    R = quat_to_matrix(*q)
    p = transform_points(np.array([[1.0, 0.0, 0.0]]), (1.0, 2.0, 0.0), q)
    assert np.allclose(p[0, :2], [1 + np.cos(yaw), 2 + np.sin(yaw)])
    assert np.allclose(R @ R.T, np.eye(3))


def test_tracker_confirms_and_follows():
    tr = Tracker(TrackerParams(confirm_hits=3))
    for k in range(10):
        t = 0.1 * k
        tr.update_camera(t, np.array([[1.0 * t, 0.0]]), np.array([2.0]))
    conf = tr.confirmed()
    assert len(conf) == 1
    assert np.isclose(conf[0].x[2], 1.0, atol=0.2)  # vận tốc ~ 1 m/s


def test_tracker_two_people_keep_ids():
    tr = Tracker()
    for k in range(10):
        t = 0.1 * k
        tr.update_camera(t, np.array([[0.0, 1.0 + 0.5 * t], [0.0, -1.0 - 0.5 * t]]), np.array([2.0, 2.0]))
    ids = sorted(t.id for t in tr.confirmed())
    assert ids == [1, 2]


def test_lidar_keeps_track_alive_after_camera_loss():
    tr = Tracker(TrackerParams(max_coast=0.6, max_lidar_only=3.0))
    for k in range(5):
        tr.update_camera(0.1 * k, np.array([[1.0, 0.0]]), np.array([1.0]))
    for k in range(5, 25):  # camera mất, LiDAR vẫn thấy
        tr.update_lidar(0.1 * k, np.array([[1.0, 0.0]]))
    assert len(tr.confirmed()) == 1
    tr.update_lidar(4.0, np.array([[1.0, 0.0]]))  # quá max_lidar_only kể từ camera
    assert len(tr.confirmed()) == 0


def test_cluster_scan_merges_legs():
    leg1 = np.array([[2.0, 0.10], [2.0, 0.13], [2.0, 0.16]])
    leg2 = np.array([[2.0, -0.16], [2.0, -0.13], [2.0, -0.10]])
    wall = np.stack([np.full(40, 4.0), np.linspace(-2, 2, 40)], -1)
    pts = np.concatenate([leg2, leg1, wall])  # thứ tự theo góc
    c = cluster_scan(pts)
    assert len(c) == 1 and np.allclose(c[0], [2.0, 0.0], atol=0.05)  # tường rộng 4 m bị loại


def test_mask_scan_near():
    pts = np.array([[1.0, 0.0], [3.0, 0.0]])
    assert mask_scan_near(pts, np.array([[1.1, 0.0]]), 0.35).tolist() == [True, False]
