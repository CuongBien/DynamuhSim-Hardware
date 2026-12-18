# Ported from AI4Robotics@62cee62:ros/social_nav/test/test_leg_pose.py
import math

import numpy as np

from dynamuhsim_social.leg_pose import (SLIGHT_TURN, STRAIGHT, TURN_IN_PLACE, LegParams, LegPoseTracker, PoseParams,
                                 detect_legs, fit_gait, orientation_increment, segment_scan, wrap)
from dynamuhsim_social.leg_sim import CLUTTER, ray_cast, run_scenario
from dynamuhsim_social.tracking import Tracker


def _scan(circles, inc_deg=0.72, sigma=0.0, seed=0):
    inc = math.radians(inc_deg)
    n = int(round(2 * math.pi / inc))
    inc = 2 * math.pi / n
    ang = -math.pi + inc * np.arange(n)
    r = ray_cast(np.array(circles, dtype=float).reshape(-1, 3), ang)
    r = r + np.random.default_rng(seed).normal(0, sigma, r.shape)
    return r, ang[0], inc


def test_orientation_increment_zones():
    w = 0.18
    # Đi thẳng: chân phải lệch phải đúng W0 -> giữ hướng.
    th, z = orientation_increment(0.3, -w, w, 0.04, 0.1, 0.04, 0.12)
    assert z == STRAIGHT and th == 0.0
    # Người đã quay trái 20°: vector (L_p, -W) biểu diễn trong hệ cũ bị quay +20° -> tìm lại đúng +20°.
    d = 20 * math.pi / 180
    a, b = 0.3 * math.cos(d) + w * math.sin(d), 0.3 * math.sin(d) - w * math.cos(d)
    th, z = orientation_increment(a, b, w, 0.04, 0.1, 0.04, 0.12)
    assert z == SLIGHT_TURN and math.isclose(th, d, abs_tol=1e-6)
    # Xoay tại chỗ: hai chân sát nhau hơn W0, hướng mới vuông góc với vector hai chân.
    th, z = orientation_increment(0.12, -0.08, w, 0.04, 0.1, 0.04, 0.12)
    assert z == TURN_IN_PLACE
    assert math.isclose(th, wrap(math.atan2(-0.08, 0.12) + math.pi / 2), abs_tol=1e-9)


def test_detect_legs_two_legs_and_rejects_wall():
    lp = LegParams.for_hardware("rplidar_c1", 0.20)
    r, a0, inc = _scan([[1.5, 0.1, 0.045], [1.5, -0.1, 0.045]], sigma=0.005)
    legs = detect_legs(r, a0, inc, lp)
    near = legs[np.hypot(legs[:, 0], legs[:, 1]) < 2.0]
    assert len(near) == 2
    for c in ([1.5, 0.1], [1.5, -0.1]):
        assert np.min(np.linalg.norm(near[:, :2] - c, axis=1)) < 0.03
    # Chỉ có tường phòng (cách 4 m, ngoài tầm phát hiện chân) -> không có chân nào.
    r, a0, inc = _scan(np.zeros((0, 3)))
    assert len(detect_legs(r, a0, inc, lp)) == 0


def test_hardware_derived_parameters():
    c1 = LegParams.for_hardware("rplidar_c1", 0.20)
    x3 = LegParams.for_hardware("ydlidar_x3", 0.20)
    assert 2.4 < c1.range_max < 3.2 and x3.range_max < c1.range_max   # X3 thưa tia hơn -> tầm ngắn hơn
    low, knee = PoseParams.for_hardware("rplidar_c1", 0.15), PoseParams.for_hardware("rplidar_c1", 0.40)
    assert low.max_pair_sep > knee.max_pair_sep                    # mặt quét thấp -> hai chân mở rộng hơn
    assert math.isclose(knee.max_pair_sep, 0.6, abs_tol=0.06)      # ~0.6 m của tác giả ở 40 cm


def test_segment_scan_joins_across_wraparound():
    lp = LegParams()
    r, a0, inc = _scan([[-1.5, 0.0, 0.05]])        # chân nằm đúng ở góc ±π
    segs = [s for s in segment_scan(r, a0, inc, lp) if np.linalg.norm(s[0].mean(0)) < 2]
    assert len(segs) == 1


def test_fit_gait_recovers_cadence():
    t = np.arange(20) * 0.1
    lp = 0.3 * np.cos(2 * math.pi * 0.9 * t + 0.7) + 0.02
    L0, f, ph, b, cost, t0 = fit_gait(t, lp, np.linspace(0.5, 1.5, 21))
    assert abs(L0 - 0.3) < 0.02 and abs(f - 0.9) < 0.03 and abs(b - 0.02) < 0.02


def test_tracker_ignores_static_clutter_without_motion():
    """Chân bàn ghế có thể thành track nhưng không bao giờ được đánh dấu 'moved'."""
    lp = LegParams.for_hardware("rplidar_c1", 0.20)
    tr = LegPoseTracker(PoseParams.for_hardware("rplidar_c1", 0.20))
    for k in range(30):
        r, a0, inc = _scan(CLUTTER, sigma=0.01, seed=k)
        poses = tr.step(0.1 * k, detect_legs(r, a0, inc, lp), (0.0, 0.0))
    assert all(not q.moved for q in poses)


def test_simulated_paper_scenario_rplidar_c1():
    """Kịch bản 1 của bài (đi thẳng, rẽ phải 55°, lùi) trên mô phỏng C1 gắn 20 cm: ngưỡng hồi quy."""
    res = run_scenario("s1_straight_turn_back", "rplidar_c1", 0.20, seed=0)
    assert res["tracked_ratio"] > 0.9
    assert res["yaw_mae_deg"] < 12.0
    assert res["pos_mae_m"] < 0.06


def test_human_tracker_receives_orientation():
    tr = Tracker()
    for k in range(5):
        tr.update_camera(0.1 * k, np.array([[2.0, 0.0]]), np.array([2.0]))
    tr.update_orientation(0.5, np.array([[2.05, 0.02]]), [1.0], [0.1], [0.05])
    (t0,) = tr.confirmed()
    assert t0.yaw == 1.0 and t0.yaw_t == 0.5
    # Ngoài cổng -> không gắn.
    tr.update_orientation(0.6, np.array([[3.5, 0.0]]), [2.0], [0.0], [0.05])
    assert t0.yaw == 1.0
