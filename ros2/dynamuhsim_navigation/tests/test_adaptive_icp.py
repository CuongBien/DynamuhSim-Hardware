"""Geometric, covariance, and replay timing regressions for E08.6C.4."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dynamuhsim_bringup"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dynamuhsim_odometry.adaptive_icp import (  # noqa: E402
    IcpConfig, ReferenceScan, between, compose, compose_covariance, linearize, match_scan,
    rotation, scan_points,
)
from dynamuhsim_odometry.adaptive_timing import MotionSample, Timeline, odom_at, ready  # noqa: E402


def corridor(beams_per_wall=100):
    along = np.linspace(-3.0, 3.0, beams_per_wall)
    return np.vstack((
        np.column_stack((along, np.full_like(along, 1.0))),
        [[np.nan, np.nan]],
        np.column_stack((along, np.full_like(along, -1.0))),
    ))


def corner():
    along = np.linspace(-2.0, 2.0, 120)
    return np.vstack((
        corridor(),
        [[np.nan, np.nan]],
        np.column_stack((np.full_like(along, 3.5), along)),
    ))


def in_body(reference, pose):
    return (reference - pose[:2]) @ rotation(pose[2])


@pytest.mark.parametrize("angle", [0.0, 0.67, math.pi / 2])
def test_corridor_weak_direction_tracks_wall_and_retains_prior_uncertainty(angle):
    cfg = IcpConfig()
    walls = corridor() @ rotation(angle).T
    axis = rotation(angle)[:, 0]
    normal = rotation(angle)[:, 1]
    truth = np.r_[axis * 0.20 + normal * 0.15, 0.08]
    prior = np.r_[axis * 0.07 - normal * 0.04, -0.02]
    prior_cov = np.diag((0.15**2, 0.15**2, 0.10**2))
    result = match_scan(in_body(walls, truth), ReferenceScan(walls, cfg), prior,
                        prior, prior_cov, cfg, directional=True)

    assert result.status == "matched"
    assert abs(result.eigenvectors[:2, 0] @ axis) > 0.995
    assert result.observability[0] == 0
    assert abs((result.pose[:2] - prior[:2]) @ axis) < 0.003
    assert abs((result.pose[:2] - truth[:2]) @ normal) < 0.018
    assert abs(result.pose[2] - truth[2]) < 0.02
    assert axis @ result.covariance[:2, :2] @ axis == pytest.approx(0.15**2, rel=0.04)
    assert normal @ result.covariance[:2, :2] @ normal < 0.01


def test_corner_localizes_holonomic_motion_and_has_full_rank():
    cfg = IcpConfig()
    walls = corner()
    truth = np.array((0.13, -0.19, 0.07))
    guess = np.array((0.05, -0.05, 0.0))
    c = np.diag((0.15**2, 0.15**2, 0.10**2))
    d0 = match_scan(in_body(walls, truth), ReferenceScan(walls, cfg), guess, guess, c, cfg, False)
    d1 = match_scan(in_body(walls, truth), ReferenceScan(walls, cfg), guess, guess, c, cfg, True)
    assert d0.status == d1.status == "matched"
    assert np.linalg.norm(d1.pose - truth) < 0.03
    np.testing.assert_allclose(d1.pose, d0.pose, atol=0.005)
    assert np.all(d1.observability > 0.95)
    assert np.linalg.eigvalsh(d1.covariance).min() > 0



def test_directional_mode_rejects_nonzero_but_weak_lidar_information():
    cfg = IcpConfig()
    along = np.linspace(-4.0, 4.0, 245)
    ripple = 0.02 * np.sin(2 * math.pi * along)
    walls = np.vstack((
        np.column_stack((along, 1.0 + ripple)),
        [[np.nan, np.nan]],
        np.column_stack((along, -1.0 + ripple)),
    ))
    prior = np.zeros(3)
    cov = np.diag((0.4**2, 0.15**2, 0.15**2))
    points = in_body(walls, np.array((0.14, 0.10, 0.04)))
    reference = ReferenceScan(walls, cfg)
    d0 = match_scan(points, reference, prior, prior, cov, cfg, False)
    d1 = match_scan(points, reference, prior, prior, cov, cfg, True)
    assert d0.status == d1.status == "matched"
    assert 0 < d1.eigenvalues[0] < cfg.weak_absolute
    assert d0.pose[0] > 0.10
    assert abs(d1.pose[0]) < 0.005
    assert d1.pose[1] == pytest.approx(d0.pose[1], abs=0.003)
    assert d1.covariance[0, 0] > 20 * d0.covariance[0, 0]


def test_normalized_hessian_does_not_depend_on_repeating_points():
    cfg = IcpConfig()
    walls = corner()
    reference = ReferenceScan(walls, cfg)
    points = walls[np.isfinite(walls).all(axis=1)]
    original = linearize(points, reference, np.zeros(3), cfg)
    repeated = linearize(np.repeat(points, 3, axis=0), reference, np.zeros(3), cfg)
    np.testing.assert_allclose(original.eigenvalues, repeated.eigenvalues)
    np.testing.assert_allclose(original.hessian, repeated.hessian, atol=1e-8)


def test_missing_scan_keeps_prior_and_composition_grows_covariance():
    cfg = IcpConfig()
    prior = np.array((0.2, 0.1, 0.05))
    covariance = np.diag((0.25, 0.25, 0.5))
    result = match_scan(np.empty((0, 2)), ReferenceScan(np.empty((0, 2)), cfg), prior,
                        prior, covariance, cfg, True)
    assert result.status == "no_geometry"
    np.testing.assert_array_equal(result.covariance, covariance)
    assert np.linalg.eigvalsh(compose_covariance(prior, prior, covariance, covariance) - covariance).min() >= 0
    origin = np.array((-1.0, 2.0, 3.0))
    np.testing.assert_allclose(between(origin, compose(origin, prior)), prior, atol=1e-12)


def test_scan_conversion_preserves_filtered_beam_slots_and_extrinsic():
    extrinsic = np.eye(4)
    extrinsic[:2, :2] = rotation(math.pi / 2)
    extrinsic[0, 3] = 0.10
    result = scan_points(np.array([1.0, np.nan, 9.0, 0.10, 2.0]), 0.0, 0.0, 0.12, 8.0, extrinsic)
    np.testing.assert_allclose(result[[0, 4]], [[0.10, 1.0], [0.10, 2.0]])
    assert np.isnan(result[1:4]).all()
    assert ReferenceScan(result, IcpConfig()).count == 0


def test_timeline_reorders_deduplicates_interpolates_and_rejects_sensor_gaps():
    timeline = Timeline(4)
    start = MotionSample(np.array((0.0, -0.1, 0.4)), np.eye(3))
    end = MotionSample(np.array((2.0, 0.3, 0.2)), np.eye(3) * 3)
    timeline.put(200, end)
    timeline.put(100, start)
    assert not timeline.put(100, start)
    assert timeline.nearest_index(181) == 1
    midpoint = odom_at(timeline, 150, 120)
    np.testing.assert_allclose(midpoint.twist, (1.0, 0.1, 0.3))
    np.testing.assert_allclose(midpoint.twist_cov, np.eye(3) * 2)
    assert odom_at(timeline, 150, 80) is None
    assert odom_at(timeline, 201, 120) is None
    assert not ready(100, 10, 120, 42, 25, 40)
    assert ready(100, 10, 125, 42, 25, 40)
    assert ready(100, 10, 120, 50, 25, 40)


def test_d_modes_recompute_tf_and_only_d2_plays_camera():
    from dynamuhsim_control.offline_slam_utils import get_odom_mode_bag_options

    for mode in ("d0", "d1", "d2"):
        topics, strip_tf, remap_ekf, remaps = get_odom_mode_bag_options(mode)
        assert strip_tf and remap_ekf
        assert "/scan" in topics and "/tf_static" in topics
        assert "/cmd_vel" not in topics
        assert ("/camera/camera/color/image_raw" in topics) == (mode == "d2")
        assert bool(remaps) == (mode == "d2")
