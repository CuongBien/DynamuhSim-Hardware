"""Real-time odometry handoff regressions without ROS or attached hardware."""
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dynamuhsim_bringup"))

from dynamuhsim_odometry.adaptive_icp import between, compose  # noqa: E402
from dynamuhsim_odometry.adaptive_timing import Timeline  # noqa: E402
from dynamuhsim_odometry.continuity import ContinuousOdometry, interpolate_pose  # noqa: E402


def pose(x=0.0, y=0.0, yaw=0.0):
    return np.array((x, y, yaw), dtype=float)


def tick(state, ekf, dt=0.1):
    return state.advance(
        ekf, dt, correction_mps=0.14, correction_radps=0.25,
        max_gap_s=0.20, max_speed_mps=1.25, max_speed_radps=1.5,
    )


def test_switch_uses_common_timestamp_across_unrelated_origins():
    state = ContinuousOdometry()
    ekf_at_scan = pose(3.0, -2.0, 0.7)
    ekf_now = compose(ekf_at_scan, pose(0.07, 0.01, 0.03))
    adaptive = pose(300.0, -50.0, -1.0)
    tick(state, ekf_at_scan)
    tick(state, ekf_now)
    before = state.pose.copy()
    assert state.set_adaptive(adaptive, ekf_at_scan, 0.18, 0.22)
    np.testing.assert_array_equal(before, state.pose)
    np.testing.assert_allclose(state.anchor[1], ekf_at_scan)
    future = compose(ekf_now, pose(0.04, 0.01, 0.03))
    tick(state, future)
    np.testing.assert_allclose(state.pose, future)


def test_correction_and_fallback_stay_continuous_while_moving():
    state = ContinuousOdometry()
    tick(state, pose())
    arbitrary_origin = pose(100.0, 50.0, 1.8)
    assert state.set_adaptive(arbitrary_origin, pose(), 0.18, 0.22)
    tick(state, pose(0.05))
    assert state.set_adaptive(compose(arbitrary_origin, pose(0.02, 0.02, 0.04)), pose(0.05), 0.18, 0.22)
    before = state.pose.copy()
    tick(state, pose(0.10))
    correction = between(compose(before, pose(0.05)), state.pose)
    assert np.linalg.norm(correction[:2]) <= 0.014001
    assert abs(correction[2]) <= 0.025001

    before = state.pose.copy()
    state.fallback()
    np.testing.assert_array_equal(before, state.pose)
    tick(state, pose(0.15))
    np.testing.assert_allclose(state.pose, compose(before, pose(0.05)))

    before = state.pose.copy()
    assert state.set_adaptive(pose(-600, 111, -2), pose(0.15), 0.18, 0.22)
    np.testing.assert_array_equal(before, state.pose)
    tick(state, pose(0.20))
    np.testing.assert_allclose(state.pose, compose(before, pose(0.05)))


def test_ekf_reset_or_long_gap_rebases_instead_of_jumping():
    state = ContinuousOdometry()
    tick(state, pose(2, 3))
    before = state.pose.copy()
    assert not tick(state, pose(0, 0))
    np.testing.assert_array_equal(state.pose, before)
    assert tick(state, pose(0.02))
    np.testing.assert_allclose(state.pose, compose(before, pose(0.02)))
    before = state.pose.copy()
    assert not tick(state, pose(0.3), dt=0.4)
    np.testing.assert_array_equal(state.pose, before)


def test_large_alignment_is_rejected_without_changing_pose():
    state = ContinuousOdometry()
    tick(state, pose())
    assert state.set_adaptive(pose(), pose(), 0.18, 0.22)
    assert not state.set_adaptive(pose(0.55), pose(), 0.18, 0.22)
    assert state.anchor is None and state.target is None
    np.testing.assert_array_equal(state.pose, pose())


def test_interpolation_respects_yaw_wrap_and_forbids_large_gaps():
    states = Timeline(5)
    states.put(100, pose(0, 2, math.radians(179)))
    states.put(200, pose(2, 4, math.radians(-179)))
    np.testing.assert_allclose(interpolate_pose(states, 150, 110), pose(1, 3, math.pi))
    assert interpolate_pose(states, 150, 50) is None
    assert interpolate_pose(states, 201, 110) is None
