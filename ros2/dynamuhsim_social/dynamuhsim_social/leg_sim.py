# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/leg_sim.py (test/simulation helper)
"""Mô phỏng scan LiDAR 2D đặt thấp quét qua chân người đang đi (ray casting), để kiểm chứng và tinh chỉnh
``leg_pose`` khi chưa có MoCap. Thuần numpy.

Mô hình dáng đi đơn giản: hai chân là hai hình trụ bán kính r ở độ cao mặt quét h, vector phải - trái trong hệ
người = (L_p, -W), L_p dao động cosin theo pha bước, biên độ tỉ lệ (hông - h)/hông (chân là con lắc quanh hông).
Thêm dao động xoay chậu ±4° (bài đo được ~8° đỉnh-đỉnh bằng MoCap), nhiễu tầm, lượng tử hóa, mất tia và vài
chân bàn ghế tĩnh làm nhiễu. Kịch bản bám theo 4 kịch bản trong bài (Gao et al., ICINCO 2023 / JIRS 2025).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from .leg_pose import LegParams, LegPoseTracker, PoseParams, detect_legs, lidar_profile, wrap

HIP = 0.9

# (thời lượng s, v_dọc m/s, v_ngang m/s, tốc độ quay rad/s) trong hệ người.
SCENARIOS = {
    # 1: đi thẳng 1.5 m, rẽ phải 55°, lùi 1.5 m
    "s1_straight_turn_back": [(1.0, 0, 0, 0), (1.5, 0.8, 0, 0), (1.2, 0.4, 0, -math.radians(55) / 1.2),
                              (2.5, -0.5, 0, 0), (0.8, 0, 0, 0)],
    # 2: đi ngang sang phải 1 m, xoay tại chỗ 180° trong 2 s, đi ngang sang trái 1 m
    "s2_sideways_spin": [(1.0, 0, 0, 0), (2.0, 0, -0.5, 0), (2.0, 0, 0, math.pi / 2.0), (2.0, 0, 0.5, 0),
                         (0.8, 0, 0, 0)],
    # 3: rẽ phải 90° rồi đi thẳng ngay
    "s3_turn90_go": [(1.0, 0, 0, 0), (1.0, 0.2, 0, -math.pi / 2), (2.5, 0.9, 0, 0), (0.8, 0, 0, 0)],
    # 4: chuyển động ngẫu nhiên (sinh theo seed)
    "s4_random": None,
}


@dataclass
class Person:
    x: float
    y: float
    yaw: float
    width: float = 0.17       # độ rộng bước W (tâm-tâm) ở mặt quét
    radius: float = 0.045
    phase: float = 0.0


def random_segments(rng: np.random.Generator, total: float = 12.0):
    segs, t = [(1.0, 0, 0, 0)], 1.0
    while t < total:
        d = float(rng.uniform(0.8, 2.0))
        kind = rng.integers(4)
        if kind == 0:
            seg = (d, float(rng.uniform(0.4, 1.0)), 0.0, float(rng.uniform(-0.4, 0.4)))
        elif kind == 1:
            seg = (d, 0.0, float(rng.choice([-1, 1]) * rng.uniform(0.3, 0.5)), 0.0)
        elif kind == 2:
            seg = (d, 0.0, 0.0, float(rng.choice([-1, 1]) * rng.uniform(0.8, 1.6)))
        else:
            seg = (d, float(rng.uniform(-0.5, -0.3)), 0.0, 0.0)   # lùi chậm
        segs.append(seg)
        t += d
    return segs


def path_min_range(name: str, start, yaw0: float, seed: int = 0, dt: float = 0.05) -> float:
    """Khoảng cách nhỏ nhất từ tâm người tới LiDAR trên quỹ đạo kịch bản (chỉ động học, không quét).

    Dùng để loại các lượt người đi xuyên qua robot: ngoài thực tế robot dừng hoặc né trước khi chạm."""
    rng = np.random.default_rng(seed)
    segs = SCENARIOS[name] if SCENARIOS.get(name) is not None else random_segments(rng)
    x, y, yaw = start[0], start[1], yaw0
    best = math.hypot(x, y)
    for dur, vf, vs, w in segs:
        for _ in range(int(round(dur / dt))):
            c, s = math.cos(yaw), math.sin(yaw)
            x += (c * vf - s * vs) * dt
            y += (s * vf + c * vs) * dt
            yaw = wrap(yaw + w * dt)
            best = min(best, math.hypot(x, y))
    return best


def legs_of(p: Person, v_fwd: float, v_side: float, w: float, h: float):
    """Tâm hai chân (L, R) tại độ cao h và góc chậu thật."""
    lever = max(0.3, (HIP - h) / HIP)
    walk = math.hypot(v_fwd, v_side)
    amp = min(0.75, 0.1 + 0.55 * abs(v_fwd)) if abs(v_fwd) > 0.05 else (0.08 if abs(w) > 0.2 else 0.0)
    lp = lever * amp * math.cos(p.phase)
    lat = p.width + (lever * 0.12 * abs(math.sin(p.phase)) if abs(v_side) > 0.05 else 0.0)
    osc = math.radians(4.0) * math.sin(p.phase) if walk > 0.05 else 0.0
    th = p.yaw + osc
    c, s = math.cos(th), math.sin(th)
    R = np.array([[c, -s], [s, c]])
    ctr = np.array([p.x, p.y])
    return ctr + R @ np.array([-lp / 2, lat / 2]), ctr + R @ np.array([lp / 2, -lat / 2])


def ray_cast(circles: np.ndarray, angles: np.ndarray, room: float = 4.0) -> np.ndarray:
    """Khoảng cách từ gốc theo từng tia tới hình tròn gần nhất hoặc tường phòng vuông cạnh 2*room."""
    ux, uy = np.cos(angles), np.sin(angles)
    with np.errstate(divide="ignore"):
        tx = np.where(np.abs(ux) > 1e-9, room / np.abs(ux), np.inf)
        ty = np.where(np.abs(uy) > 1e-9, room / np.abs(uy), np.inf)
    rng = np.minimum(tx, ty)
    if len(circles):
        cx, cy, r = circles[:, 0][None], circles[:, 1][None], circles[:, 2][None]
        tc = ux[:, None] * cx + uy[:, None] * cy
        d2 = cx * cx + cy * cy - tc * tc
        disc = r * r - d2
        hit = (disc >= 0) & (tc > 0)
        t = np.where(hit, tc - np.sqrt(np.maximum(disc, 0)), np.inf)
        rng = np.minimum(rng, t.min(1))
    return rng


CLUTTER = np.array([  # chân ghế (vuông 0.4 m, ống 3 cm) + chân bàn gỗ
    [-1.5, 1.5, 0.015], [-1.1, 1.5, 0.015], [-1.5, 1.9, 0.015], [-1.1, 1.9, 0.015],
    [1.0, -2.2, 0.025], [1.8, -2.2, 0.025],
])


def run_scenario(name: str, profile: str = "rplidar_c1", lidar_height: float = 0.20, seed: int = 0,
                 start=(2.2, 0.3), clutter: bool = True, leg_params: LegParams | None = None,
                 pose_params: PoseParams | None = None, rate_hz: float | None = None, trace: list | None = None,
                 yaw0: float | None = None):
    """Chạy một kịch bản; trả dict sai số hướng/vị trí và thời gian xử lý mỗi scan.

    yaw0: hướng ban đầu của người (mặc định: quay mặt về LiDAR)."""
    prof = lidar_profile(profile)
    rng = np.random.default_rng(seed)
    rate = rate_hz or prof["rate_hz"]
    dt = 1.0 / rate
    inc = math.radians(prof["angle_inc_deg"]) * (rate / prof["rate_hz"])
    n_beams = int(round(2 * math.pi / inc))
    inc = 2 * math.pi / n_beams
    angles = -math.pi + inc * np.arange(n_beams)
    lp = leg_params or LegParams.for_hardware(profile, lidar_height)
    pp = pose_params or PoseParams.for_hardware(profile, lidar_height)
    tracker = LegPoseTracker(pp)
    segs = SCENARIOS[name] if SCENARIOS.get(name) is not None else random_segments(rng)
    person = Person(x=start[0], y=start[1], yaw=math.atan2(-start[1], -start[0]) if yaw0 is None else yaw0,
                    width=float(rng.uniform(0.14, 0.2)), radius=float(np.clip(lp.leg_radius + rng.normal(0, 0.005),
                                                                              0.03, 0.06)))
    errs, perr, vel_errs, times = [], [], [], []
    hist_xy = []
    t = 0.0
    for dur, vf, vs, w in segs:
        for _ in range(int(round(dur / dt))):
            t += dt
            c, s = math.cos(person.yaw), math.sin(person.yaw)
            person.x += (c * vf - s * vs) * dt
            person.y += (s * vf + c * vs) * dt
            person.yaw = wrap(person.yaw + w * dt)
            stride = 1.2
            f = math.hypot(vf, vs) / stride if math.hypot(vf, vs) > 0.05 else (1.0 if abs(w) > 0.2 else 0.0)
            person.phase += 2 * math.pi * f * dt
            L, R = legs_of(person, vf, vs, w, lidar_height)
            circles = [[*L, person.radius], [*R, person.radius]]
            if clutter:
                circles += CLUTTER.tolist()
            r = ray_cast(np.array(circles), angles)
            r = r + rng.normal(0, prof["range_sigma"], r.shape)
            if prof["range_quant"] > 0:
                r = np.round(r / prof["range_quant"]) * prof["range_quant"]
            r[rng.random(r.shape) < 0.02] = np.inf
            t0 = time.perf_counter()
            legs = detect_legs(r, angles[0], inc, lp)
            poses = tracker.step(t, legs, (0.0, 0.0))
            times.append(time.perf_counter() - t0)
            hist_xy.append((t, person.x, person.y))
            gt = np.array([person.x, person.y])
            cand = [q for q in poses if q.confirmed and math.hypot(q.x - gt[0], q.y - gt[1]) < 0.5]
            if t < 1.0 or not cand:
                if t >= 1.0:
                    errs.append(np.nan)
                continue
            q = min(cand, key=lambda k: math.hypot(k.x - gt[0], k.y - gt[1]))
            errs.append(abs(math.degrees(wrap(q.yaw - person.yaw))))
            if trace is not None:
                swap = np.linalg.norm(q.left - L) > np.linalg.norm(q.left - R)
                trace.append((round(t, 2), round(math.degrees(person.yaw), 1), round(math.degrees(q.yaw), 1),
                              q.zone, q.n_legs, bool(swap), round(q.step_width, 3),
                              np.round(L, 2).tolist(), np.round(R, 2).tolist(), np.round(legs[:, :2], 2).tolist(),
                              round(q.vx, 2), round(q.vy, 2)))
            perr.append(math.hypot(q.x - gt[0], q.y - gt[1]))
            if math.hypot(vf, vs) > 0.3 and math.hypot(q.vx, q.vy) > 0.2:
                # baseline phổ biến: hướng = hướng vận tốc của track (sai khi đi ngang / lùi / xoay tại chỗ)
                vel_errs.append(abs(math.degrees(wrap(math.atan2(q.vy, q.vx) - person.yaw))))
    e = np.array(errs, dtype=float)
    return dict(
        scenario=name, profile=profile, height=lidar_height,
        yaw_mae_deg=float(np.nanmean(e)) if np.isfinite(e).any() else float("nan"),
        yaw_med_deg=float(np.nanmedian(e)) if np.isfinite(e).any() else float("nan"),
        tracked_ratio=float(np.isfinite(e).mean()) if len(e) else 0.0,
        pos_mae_m=float(np.mean(perr)) if perr else float("nan"),
        vel_dir_mae_deg=float(np.mean(vel_errs)) if vel_errs else float("nan"),
        ms_per_scan=1000.0 * float(np.mean(times)), ms_p95=1000.0 * float(np.percentile(times, 95)),
        n_tracks_end=len(tracker.tracks),
    )
