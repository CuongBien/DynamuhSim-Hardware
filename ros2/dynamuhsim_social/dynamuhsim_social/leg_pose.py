# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/leg_pose.py
"""Tư thế người (vị trí + hướng thân) từ LiDAR 2D đặt thấp, theo Gao et al.

Tham khảo:
  - Z. Gao, Z. Wang, L. Saint-Bauzel, F. Ben Amar, "Large Workspace Frontal Human Following for Mobile
    Robots Utilizing 2D LiDAR", J. Intelligent & Robotic Systems 111:25 (2025).
  - Cùng nhóm tác giả, "2D LiDAR-Based Human Pose Tracking for a Mobile Robot", ICINCO 2023 (mô tả chi tiết
    phần theo dõi tư thế mà bài JIRS dùng lại).

Chuỗi xử lý (mọi thứ thuần numpy/scipy, chạy CPU, không phụ thuộc ROS để unit test được):
  1. ``detect_legs``: tách scan thành cụm bằng ngưỡng nhảy khoảng cách THÍCH NGHI theo bước góc của LiDAR,
     lọc theo bề rộng, ước lượng tâm + bán kính chân (khớp đường tròn dạng đại số khi đủ điểm, nếu không thì
     dời tâm cụm ra sau một đoạn 2r/π dọc tia nhìn). Bài gốc dùng NLopt MMA; ở đây dùng nghiệm đóng để rẻ.
  2. ``orientation_increment``: phân vùng ý định chuyển động (đi thẳng / đi thẳng rẽ nhẹ / xoay tại chỗ /
     đi ngang / đứng yên / không rõ) dựa trên vector hai chân trong hệ người và độ rộng bước W0, trả về số gia
     hướng làm "hướng giả đo" cho Kalman.
  3. ``LegPoseTracker``: Kalman gia tốc không đổi 9 trạng thái [x, y, θ, ẋ, ẏ, θ̇, ẍ, ÿ, θ̈] cho từng người,
     ghép chân trái/phải bằng Hungarian với vị trí chân dự đoán (mô hình dáng đi cosin khi đi thẳng, đối xứng
     khi chuyển động bất thường), xử lý chân bị che bằng vùng khuất sau chân thấy được.

Khác với bài gốc (một người, robot luôn chủ động đứng trước mặt người, Hokuyo URG-04LX ở 40 cm):
  - bám NHIỀU người (robot né mọi người xung quanh), Hungarian theo cặp chân + ràng buộc ghép cặp;
  - nhãn trái/phải theo thứ tự ngang trong hệ người (ghép láng giềng gần nhất đổi nhãn khi chân vung ~0.3 m/scan);
  - người xuất hiện khi đang đi: W0 chỉ hiệu chỉnh lúc đứng yên, hướng ban đầu theo hai chân, lật 180° một lần
    trong vài giây đầu nếu hướng ngược vận tốc (trừ khi người đã đứng yên đủ lâu như giả thiết của bài);
  - hay nhìn người từ bên hông (hai chân che nhau): khi đi nhanh thêm số đo hướng = hướng vận tốc; khi chỉ thấy
    một chân thì để KF tự quay theo θ̇ trong occl_coast_time giây đầu;
  - nhận dạng dáng đi bằng bình phương tối thiểu trên lưới tần số thay cho COBYLA + 200 khởi tạo ngẫu nhiên.
Các tham số mặc định được suy ra từ phần cứng thật của xe (``LIDAR_PROFILES``, ``LegParams.for_hardware``,
``PoseParams.for_hardware``) chứ không chép số của Hokuyo gắn cao 40 cm trong bài.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, fields

import numpy as np
from scipy.optimize import linear_sum_assignment

TWO_PI = 2.0 * math.pi

# ----------------------------------------------------------------------------------------------- phần cứng
# Thông số danh định (datasheet). Bước góc thật luôn lấy từ LaserScan.angle_increment lúc chạy; các giá trị dưới
# đây chỉ dùng để suy ra ngưỡng mặc định (tầm phát hiện chân, dt ban đầu, nhiễu đo).
LIDAR_PROFILES = {
    # SLAMTEC RPLIDAR C1 (C1M1): 5 kHz, 8-12 Hz (điển hình 10 Hz) -> 0.72°, 0.05-12 m, sai số ±30 mm,
    # độ phân giải 15 mm.
    "rplidar_c1": dict(rate_hz=10.0, angle_inc_deg=0.72, range_min=0.05, range_max=12.0,
                       range_sigma=0.015, range_quant=0.015),
    # YDLIDAR X3: 3 kHz, 5-10 Hz. Mặc định giả định 7 Hz -> 0.84°, 0.12-8 m. Sai số tầm chưa xác minh được từ
    # datasheet chính thức; giả định cùng cỡ dòng X2/X4 (~2 % ở 1-8 m) -> sigma ~ 1.5-2 cm ở tầm 1-2 m.
    "ydlidar_x3": dict(rate_hz=7.0, angle_inc_deg=0.84, range_min=0.12, range_max=8.0,
                       range_sigma=0.02, range_quant=0.0),
}


def lidar_profile(name: str) -> dict:
    if name not in LIDAR_PROFILES:
        raise ValueError(f"lidar_profile phải là một trong {sorted(LIDAR_PROFILES)}, nhận '{name}'")
    return dict(LIDAR_PROFILES[name])


def wrap(a):
    """Góc về (-π, π]."""
    return (np.asarray(a) + math.pi) % TWO_PI - math.pi if np.ndim(a) else (a + math.pi) % TWO_PI - math.pi


# ----------------------------------------------------------------------------------------- 1. phát hiện chân
@dataclass
class LegParams:
    """Tham số phát hiện chân. Dùng ``LegParams.for_hardware`` để có mặc định đúng với LiDAR + độ cao gắn."""

    # Hình học chân tại mặt quét. Mặt quét của xe ở ~15-25 cm (cẳng chân), nhỏ hơn đầu gối (~40 cm trong bài):
    # bán kính cẳng chân + quần ~ 3.5-5.5 cm.
    leg_radius: float = 0.045
    r_min: float = 0.025
    r_max: float = 0.08
    leg_w_min: float = 0.03          # bề rộng dây cung tối thiểu của một cụm chân (m)
    leg_w_max: float = 0.22          # tối đa; cụm rộng hơn (tới 2x) được thử tách thành hai chân dính nhau
    min_pts: int = 3                 # số điểm tối thiểu một chân (bài: 3)
    fit_min_pts: int = 6             # chỉ khớp đường tròn khi đủ điểm; ít hơn dùng hình học dây cung
    fit_rms_max: float = 0.02        # sai số khớp tối đa (m) ~ nhiễu tầm của LiDAR
    gap_min: float = 0.05            # ngưỡng nhảy khoảng cách tối thiểu giữa hai điểm liên tiếp (m)
    gap_k: float = 2.5               # ... hoặc gap_k * khoảng cách hai tia kề nhau ở tầm đó
    max_missing_beams: int = 2       # số tia mất liên tiếp vẫn coi là cùng cụm
    range_min: float = 0.15          # bỏ điểm quá gần (trụ khung, dây, bánh xe)
    range_max: float = 3.6           # tầm tối đa còn đủ min_pts điểm trên một chân (suy ra từ bước góc)

    @classmethod
    def for_hardware(cls, profile: str = "rplidar_c1", lidar_height: float = 0.20, **overrides):
        """Suy ra tham số từ LiDAR và độ cao mặt quét.

        - Tầm phát hiện chân: chân đường kính 2r cần ít nhất ``min_pts`` điểm -> (min_pts-1) bước góc phủ được
          ~0.8 * 2r -> r_det = 1.6 r / ((min_pts-1) * Δθ). C1 (0.72°, r = 4.4 cm ở 20 cm): ~2.8 m;
          X3 (0.84° ở 7 Hz): ~2.4 m. Xa hơn thì chỉ còn tâm cụm của human_tracker, không có hướng.
        - Mặt quét thấp (cẳng chân) -> bán kính danh định nhỏ hơn ở đầu gối.
        - Ngưỡng sai số khớp lấy theo nhiễu tầm của LiDAR.
        """
        prof = lidar_profile(profile)
        p = cls()
        # Bán kính danh định nội suy tuyến tính: ~4.0 cm ở 10 cm (mắt cá) -> ~5.5 cm ở 45 cm (đầu gối).
        p.leg_radius = float(np.clip(0.040 + (lidar_height - 0.10) * (0.015 / 0.35), 0.035, 0.06))
        dth = math.radians(prof["angle_inc_deg"])
        # Hệ số 0.8: hai mép cung gần như song song tia nên thường không trả về điểm.
        p.range_max = float(min(prof["range_max"], 0.8 * 2.0 * p.leg_radius / ((p.min_pts - 1) * dth)))
        p.range_min = max(prof["range_min"], 0.15)
        p.fit_rms_max = max(0.01, 1.3 * prof["range_sigma"])
        for k, v in overrides.items():
            setattr(p, k, v)
        return p


def segment_scan(ranges, angle_min: float, angle_inc: float, p: LegParams, valid_mask=None):
    """Tách scan thành các cụm điểm liên tiếp. Trả list (points [n, 2], ranges [n])."""
    r = np.asarray(ranges, dtype=float)
    ok = np.isfinite(r) & (r >= p.range_min) & (r <= p.range_max)
    if valid_mask is not None:
        ok &= valid_mask
    idx = np.flatnonzero(ok)
    if idx.size == 0:
        return []
    rr = r[idx]
    ang = angle_min + angle_inc * idx
    pts = np.stack([rr * np.cos(ang), rr * np.sin(ang)], -1)
    step = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    thr = np.maximum(p.gap_min, p.gap_k * np.minimum(rr[:-1], rr[1:]) * abs(angle_inc))
    brk = (step > thr) | (np.diff(idx) > p.max_missing_beams + 1)
    cuts = np.flatnonzero(brk) + 1
    starts = np.r_[0, cuts]
    ends = np.r_[cuts, idx.size]
    segs = [(pts[s:e], rr[s:e]) for s, e in zip(starts, ends)]
    # Scan 360°: nối cụm cuối với cụm đầu nếu chúng kề nhau qua mốc 0/2π.
    n_beams = len(r)
    if len(segs) > 1 and abs(n_beams * angle_inc) >= TWO_PI - 2 * abs(angle_inc):
        wrap_gap = (idx[0] + n_beams) - idx[-1]
        if wrap_gap <= p.max_missing_beams + 1 and \
                np.linalg.norm(pts[0] - pts[-1]) <= max(p.gap_min, p.gap_k * min(rr[0], rr[-1]) * abs(angle_inc)):
            first, last = segs[0], segs[-1]
            segs = [(np.vstack([last[0], first[0]]), np.r_[last[1], first[1]])] + segs[1:-1]
    return segs


def _fit_circle(pts: np.ndarray):
    """Khớp đường tròn đại số (Kåsa), trả (cx, cy, r, rms) hoặc None."""
    x, y = pts[:, 0], pts[:, 1]
    A = np.stack([2 * x, 2 * y, np.ones_like(x)], -1)
    b = x * x + y * y
    try:
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy, c = sol
    r2 = c + cx * cx + cy * cy
    if r2 <= 0:
        return None
    r = math.sqrt(r2)
    rms = float(np.sqrt(np.mean((np.hypot(x - cx, y - cy) - r) ** 2)))
    return cx, cy, r, rms


def _leg_from_cluster(pts: np.ndarray, rng: np.ndarray, angle_inc: float, p: LegParams):
    """Một cụm -> (x, y, r) nếu giống chân, ngược lại None."""
    n = len(pts)
    if n < p.min_pts:
        return None
    width = float(np.linalg.norm(pts[-1] - pts[0]))
    if not (p.leg_w_min <= width <= p.leg_w_max):
        return None
    mean = pts.mean(0)
    dist = float(np.linalg.norm(mean))
    u = mean / max(dist, 1e-6)
    if n >= p.fit_min_pts:
        fit = _fit_circle(pts)
        if fit is not None:
            cx, cy, r, rms = fit
            # Tâm phải nằm SAU cung thấy được (xa cảm biến hơn), bán kính hợp lý, sai số khớp nhỏ.
            if p.r_min <= r <= p.r_max and rms <= p.fit_rms_max and math.hypot(cx, cy) > dist:
                return cx, cy, r
    # Hình học dây cung: dây đo được hụt khoảng một bước tia; điểm trung bình của nửa cung nằm trước tâm 2r/π.
    beam = float(np.mean(rng)) * abs(angle_inc)
    r = float(np.clip(0.5 * (width + beam), p.r_min, p.r_max))
    c = mean + u * (2.0 * r / math.pi)
    return float(c[0]), float(c[1]), r


def detect_legs(ranges, angle_min: float, angle_inc: float, p: LegParams, valid_mask=None) -> np.ndarray:
    """LaserScan -> mảng chân [M, 4] (x, y, r, số điểm) trong frame của LiDAR."""
    out = []
    for pts, rng in segment_scan(ranges, angle_min, angle_inc, p, valid_mask):
        width = float(np.linalg.norm(pts[-1] - pts[0])) if len(pts) > 1 else 0.0
        if p.leg_w_max < width <= 2.2 * p.leg_w_max and len(pts) >= 2 * p.min_pts:
            # Hai chân đứng sát nhau thành một cụm: tách ở điểm xa nhất (khe giữa hai chân) trong 60 % giữa cụm.
            lo, hi = int(0.2 * len(pts)), int(math.ceil(0.8 * len(pts)))
            k = lo + int(np.argmax(rng[lo:hi]))
            parts = [(pts[:k], rng[:k]), (pts[k:], rng[k:])]
            legs = [_leg_from_cluster(a, b, angle_inc, p) for a, b in parts]
            if all(leg is not None for leg in legs):
                out += [(*leg, len(a)) for leg, (a, _) in zip(legs, parts)]
            continue
        leg = _leg_from_cluster(pts, rng, angle_inc, p)
        if leg is not None:
            out.append((*leg, len(pts)))
    return np.array(out, dtype=float).reshape(-1, 4)


# ------------------------------------------------------------------------------- 2. phân vùng ý định / hướng
STAND, SIDEWAYS, STRAIGHT, SLIGHT_TURN, TURN_IN_PLACE, UNKNOWN = range(6)
ZONE_NAMES = ("stand", "sideways", "straight", "slight_turn", "turn_in_place", "unknown")


def orientation_increment(a: float, b: float, w0: float, tol_x: float, tol_y: float, tol_turn: float,
                          r_unknown: float):
    """Số gia hướng từ vector hai chân d = phải - trái biểu diễn trong hệ người hiện tại (a: dọc, b: ngang).

    Giả thiết của bài: khi đi bình thường độ rộng bước gần như không đổi (= w0), tức chân phải nằm trên đường
    thẳng song song cách chân trái w0 về bên phải. Khi đi thẳng b ≈ -w0 và hướng giữ nguyên.
      - |a| <= tol_y                     : hai chân ngang hàng -> đứng yên / đi ngang, hướng giữ nguyên.
      - |-b - w0| < tol_x                : vùng đi thẳng, giữ nguyên.
      - -b > w0 + tol_x hoặc |d| > w0 + tol_turn : đi thẳng rẽ nhẹ, quay hệ người một góc θ nhỏ nhất sao cho
        thành phần ngang của d bằng đúng -w0:  b cosθ - a sinθ = -w0.
      - |d| < r_unknown                  : không rõ (chân chéo / chồng nhau), giữ nguyên.
      - còn lại                          : xoay tại chỗ, mặt phẳng dọc vuông góc với d: θ = atan2(b, a) + π/2.
    Trả (θ, vùng). θ ngoài ±π/2 bị coi là không nhất quán -> 0.
    """
    rho2 = a * a + b * b
    if abs(a) <= tol_y:
        return 0.0, STAND
    if abs(-b - w0) < tol_x:
        return 0.0, STRAIGHT
    if -b > w0 + tol_x or rho2 > (w0 + tol_turn) ** 2:
        rho = math.sqrt(rho2)
        if rho < w0:
            return 0.0, UNKNOWN
        phi = math.atan2(a, b)
        base = math.acos(max(-1.0, min(1.0, -w0 / rho)))
        th = min((wrap(base - phi), wrap(-base - phi)), key=abs)
        zone = SLIGHT_TURN
    elif rho2 < r_unknown ** 2:
        return 0.0, UNKNOWN
    else:
        th = wrap(math.atan2(b, a) + math.pi / 2)
        zone = TURN_IN_PLACE
    if abs(th) > math.pi / 2:
        return 0.0, UNKNOWN
    return th, zone


# ----------------------------------------------------------------------------------------- 3. Kalman tư thế
class PoseKF:
    """KF gia tốc không đổi cho (x, y, θ), nhiễu quá trình kiểu Wiener rời rạc trên gia tốc."""

    def __init__(self, x0: float, y0: float, th0: float, sigma_acc_xy: float, sigma_acc_th: float):
        self.x = np.zeros(9)
        self.x[:3] = x0, y0, th0
        self.P = np.diag([0.05 ** 2, 0.05 ** 2, 0.3 ** 2, 1.0, 1.0, 1.0, 4.0, 4.0, 4.0])
        self.q = np.array([sigma_acc_xy ** 2, sigma_acc_xy ** 2, sigma_acc_th ** 2])

    @staticmethod
    def _FQ(dt: float, q: np.ndarray):
        F = np.eye(9)
        idx = np.arange(3)
        F[idx, idx + 3] = dt
        F[idx, idx + 6] = 0.5 * dt * dt
        F[idx + 3, idx + 6] = dt
        g = np.array([0.5 * dt * dt, dt, 1.0])
        Q = np.zeros((9, 9))
        for i in range(3):
            s = [i, i + 3, i + 6]
            Q[np.ix_(s, s)] = q[i] * np.outer(g, g)
        return F, Q

    def predict(self, dt: float):
        if dt <= 0:
            return
        F, Q = self._FQ(dt, self.q)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.x[2] = wrap(self.x[2])

    def peek(self, dt: float) -> np.ndarray:
        F, _ = self._FQ(max(dt, 0.0), self.q)
        return F @ self.x

    def update_yaw(self, z: float, var: float):
        h = np.zeros(9)
        h[2] = 1.0
        y = wrap(z - self.x[2])
        S = self.P[2, 2] + var
        K = self.P[:, 2] / S
        self.x = self.x + K * y
        self.P = self.P - np.outer(K, self.P[2, :])
        self.P = 0.5 * (self.P + self.P.T)
        self.x[2] = wrap(self.x[2])

    def update(self, z: np.ndarray, r_diag: np.ndarray):
        z = np.asarray(z, dtype=float).copy()
        z[2] = self.x[2] + wrap(z[2] - self.x[2])     # đo hướng gần trạng thái nhất (bỏ nhảy 2π)
        S = self.P[:3, :3] + np.diag(r_diag)
        K = self.P[:, :3] @ np.linalg.inv(S)
        self.x = self.x + K @ (z - self.x[:3])
        self.P = (np.eye(9) - K[:, :3] @ np.eye(3, 9)) @ self.P
        self.P = 0.5 * (self.P + self.P.T)
        self.x[2] = wrap(self.x[2])


# ------------------------------------------------------------------------------------- 4. bộ bám nhiều người
@dataclass
class PoseParams:
    # Phân vùng ý định (số của mã tác giả, W0 mặc định 0.216 m ở đầu gối).
    step_width: float = 0.18         # W0 ban đầu; tự hiệu chỉnh khi người đứng yên trong calib_time giây đầu
    calib_time: float = 3.0
    step_width_min: float = 0.08
    step_width_max: float = 0.35
    tol_x_max: float = 0.04
    tol_x_min: float = 0.01
    tol_y: float = 0.10
    tol_turn: float = 0.04
    r_unknown_ratio: float = 0.15 / 0.216   # bán kính vùng "không rõ" tỉ lệ với W0
    zone_gain: float = 0.6           # mã tác giả: số gia * 0.6
    max_yaw_rate_step: float = math.pi / 1.5   # rad/s: số gia mỗi bước bị kẹp ở max_yaw_rate_step * dt
    static_gain: float = 0.3         # kéo hướng về pháp tuyến hai chân khi người đứng yên
    vel_gain: float = 0.4            # kéo hướng về hướng vận tốc khi đi nhanh về phía trước
    vel_min: float = 0.28            # m/s
    vel_meas_speed: float = 0.6      # m/s: trên ngưỡng này dùng hướng vận tốc làm số đo hướng (mở rộng)
    vel_meas_sigma: float = 0.35     # rad ở đúng vel_meas_speed, giảm tỉ lệ nghịch với tốc độ
    vel_window: float = 0.6          # s: cửa sổ hồi quy vận tốc tâm người (~ nửa chu kỳ bước)
    # Kalman. Bài dùng σ_acc = 10 m/s² (xy) và π rad/s² với Hokuyo URG-04LX. Ở mặt quét 20 cm với C1 (±3 cm) tâm
    # hai chân nhiễu hơn và hay chỉ thấy một chân, σ = 10 làm vận tốc giật tới vài m/s; 2.5 m/s² vẫn bám được
    # gia tốc đi bộ thường (< 2 m/s²).
    sigma_acc_xy: float = 2.5
    sigma_acc_th: float = math.pi
    meas_sigma_xy: float = 0.03      # bài: 0.03 m
    meas_sigma_th: float = math.pi / 15     # bài: π/15 khi thấy hai chân
    meas_sigma_th_one_leg: float = 0.3      # mã tác giả: 0.09 rad² khi một chân bị che
    one_leg_xy_factor: float = 3.0   # tâm người suy từ chân khuất -> nhiễu vị trí lớn hơn
    # Ghép dữ liệu.
    leg_gate: float = 0.15           # m, cộng thêm swing_speed * dt
    swing_speed: float = 2.0         # m/s: tốc độ cẳng chân lúc vung ở mặt quét thấp
    min_pair_sep: float = 0.06
    label_lat_margin: float = 0.06   # m: chênh ngang tối thiểu để gán trái/phải theo thứ tự ngang
    max_pair_sep: float = 0.72       # suy ra từ độ cao mặt quét (for_hardware)
    new_track_clearance: float = 0.35
    stride_init_sep: float = 0.30    # m: cặp chân mở rộng hơn -> khởi tạo hướng dọc theo hai chân
    # Che khuất (phương trình 6-7 của bài): α = exp(-T_o / occl_tau).
    occl_tau: float = 1.0
    occl_coast_time: float = 0.5
    # Mô hình dáng đi L_p = L0 cos(2π f t + φ) + b, khớp trên ~1 chu kỳ (2 s), trọng số 1/j².
    gait_window: float = 2.0
    gait_f_min: float = 0.5
    gait_f_max: float = 1.5
    gait_speed_min: float = 0.39     # m/s (mã tác giả: v² > 0.15)
    gait_yaw_rate_max: float = 0.25
    # Vòng đời track.
    confirm_hits: int = 3
    tentative_timeout: float = 0.3
    max_coast: float = 0.6
    merge_dist: float = 0.25
    # Gỡ nhập nhằng trước/sau (bài giả định người đứng quay mặt về robot lúc khởi tạo; với nhiều người điều này
    # không đúng nên lật 180° nếu hướng ngược vận tốc đủ lâu).
    flip_speed: float = 0.55         # đi lùi hiếm khi nhanh hơn ~0.5 m/s
    flip_angle: float = math.radians(120)
    flip_time: float = 0.5
    flip_window: float = 4.0
    late_flip_speed: float = 0.6     # sau flip_window: chỉ lật khi đi nhanh hơn tốc độ lùi bình thường ...
    late_flip_time: float = 1.2      # ... và ngược hướng liên tục lâu như vậy (gỡ hướng bị lật do đổi nhãn chân)
    still_lock_time: float = 0.8     # s đứng yên sau khi xuất hiện -> khóa giả thiết quay mặt về robot
    moved_speed: float = 0.25        # người đã từng đi nhanh hơn ngưỡng này -> không phải chân bàn ghế

    @classmethod
    def for_hardware(cls, profile: str = "rplidar_c1", lidar_height: float = 0.20, **overrides):
        """Ngưỡng phụ thuộc độ cao mặt quét và nhiễu LiDAR.

        - Khoảng cách hai chân lớn nhất: chân xoay quanh hông (~0.9 m) nên ở độ cao h độ mở bằng
          độ mở ở sàn (~0.8 m) nhân (hông - h)/hông, cộng 10 cm biên. Ở 0.40 m (bài) cho 0.64 m ≈ 0.6 của tác giả;
          ở 0.20 m (xe này) cho 0.72 m.
        - Tốc độ vung chân ở mặt quét cũng tỉ lệ (hông - h)/hông.
        - Nhiễu đo vị trí người (trung bình hai chân) theo nhiễu tầm của LiDAR.
        """
        prof = lidar_profile(profile)
        p = cls()
        hip = 0.9
        lever = float(np.clip((hip - lidar_height) / hip, 0.3, 1.0))
        p.max_pair_sep = 0.8 * lever + 0.1
        p.swing_speed = 2.6 * lever
        p.meas_sigma_xy = max(0.03, 1.5 * prof["range_sigma"])
        for k, v in overrides.items():
            setattr(p, k, v)
        return p


@dataclass
class PersonPose:
    id: int
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    yaw_rate: float
    yaw_std: float
    left: np.ndarray
    right: np.ndarray
    n_legs: int
    zone: int
    confirmed: bool
    moved: bool
    step_width: float


@dataclass
class _Track:
    id: int
    kf: PoseKF
    left: np.ndarray
    right: np.ndarray
    t: float
    t_start: float
    w0: float
    hits: int = 1
    confirmed: bool = False
    last_seen: float = 0.0
    n_legs: int = 2
    zone: int = STAND
    occl_time: float = 0.0
    calib: list = field(default_factory=list)
    calibrated: bool = False
    lat_hist: deque = field(default_factory=lambda: deque(maxlen=30))
    leg_hist: deque = field(default_factory=lambda: deque(maxlen=30))
    gait_hist: deque = field(default_factory=lambda: deque(maxlen=40))   # (t, L_p)
    ctr_hist: deque = field(default_factory=lambda: deque(maxlen=40))    # (t, x, y, trọng số)
    flip_acc: float = 0.0
    flipped: bool = False
    still_time: float = 0.0
    yaw_prev: float = 0.0
    moved: bool = False
    pred_left: np.ndarray | None = None
    pred_right: np.ndarray | None = None


def robust_velocity(hist) -> tuple[float, float]:
    """Hồi quy tuyến tính có trọng số của (x, y) theo t; trả (vx, vy), (0, 0) nếu chưa đủ dữ liệu."""
    if len(hist) < 3:
        return 0.0, 0.0
    h = np.asarray(hist, dtype=float)
    t, w = h[:, 0] - h[-1, 0], h[:, 3]
    tm = np.sum(w * t) / np.sum(w)
    var = np.sum(w * (t - tm) ** 2)
    if var < 1e-6:
        return 0.0, 0.0
    vx = np.sum(w * (t - tm) * (h[:, 1] - np.sum(w * h[:, 1]) / np.sum(w))) / var
    vy = np.sum(w * (t - tm) * (h[:, 2] - np.sum(w * h[:, 2]) / np.sum(w))) / var
    return float(vx), float(vy)


def fit_gait(ts: np.ndarray, lp: np.ndarray, f_grid: np.ndarray):
    """Khớp L_p(t) = L0 cos(2π f t + φ) + b, trọng số w_j = 1/j² (j = 1 là mẫu mới nhất).

    Bài dùng COBYLA + 200 khởi tạo ngẫu nhiên mỗi khung. Với f cố định mô hình tuyến tính theo
    (L0 cosφ, -L0 sinφ, b) nên quét lưới f và giải bình phương tối thiểu có trọng số -> nghiệm toàn cục,
    tất định, ~vài chục µs. Trả (L0, f, φ, b, cost) hoặc None.
    """
    n = len(ts)
    if n < 8:
        return None
    j = np.arange(n, 0, -1, dtype=float)
    sw = 1.0 / j                                     # sqrt của trọng số 1/j²
    best = None
    t0 = ts[-1]
    tt = ts - t0
    for f in f_grid:
        w = TWO_PI * f * tt
        A = np.stack([np.cos(w), np.sin(w), np.ones_like(w)], -1) * sw[:, None]
        sol, *_ = np.linalg.lstsq(A, lp * sw, rcond=None)
        cost = float(np.sum((A @ sol - lp * sw) ** 2))
        if best is None or cost < best[-1]:
            best = (f, sol, cost)
    f, (c, s, b), cost = best
    return math.hypot(c, s), f, math.atan2(-s, c), b, cost, t0


class LegPoseTracker:
    """Bám tư thế nhiều người từ các chân phát hiện được (frame toàn cục, thường là odom)."""

    def __init__(self, params: PoseParams | None = None):
        self.p = params or PoseParams()
        self.tracks: list[_Track] = []
        self._next_id = 1
        self._f_grid = np.linspace(self.p.gait_f_min, self.p.gait_f_max, 21)

    # ------------------------------------------------------------------ dự đoán chân
    def _predict_legs(self, tr: _Track, dt: float):
        s = tr.kf.peek(dt)
        c, th = s[:2], s[2]
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        speed = math.hypot(s[3], s[4])
        lp = None
        if tr.zone in (STRAIGHT, SLIGHT_TURN) and speed > self.p.gait_speed_min and \
                abs(s[5]) < self.p.gait_yaw_rate_max and len(tr.gait_hist) >= 8:
            h = np.array(tr.gait_hist)
            g = fit_gait(h[:, 0], h[:, 1], self._f_grid)
            if g is not None:
                L0, f, ph, b, _, t0 = g
                L0 = min(L0, self.p.max_pair_sep)
                lp = L0 * math.cos(TWO_PI * f * (tr.t + dt - t0) + ph) + b
        if lp is not None:
            # Chuyển động thường (đi thẳng): R - L = (L_p, -W0) trong hệ người.
            d = R @ np.array([lp, -tr.w0])
        else:
            # Chuyển động bất thường: giữ vector hai chân, quay theo θ̇ dt, đối xứng quanh tâm dự đoán.
            d0 = tr.right - tr.left
            a = s[5] * dt
            d = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]) @ d0
        return c - 0.5 * d, c + 0.5 * d

    # ------------------------------------------------------------------ một bước
    def step(self, t: float, legs: np.ndarray, sensor_xy) -> list[PersonPose]:
        """legs [M, >=2] trong frame toàn cục (x, y, ...), sensor_xy: vị trí LiDAR trong cùng frame."""
        p = self.p
        legs = np.asarray(legs, dtype=float)
        legs = legs.reshape(-1, legs.shape[-1])[:, :2] if legs.size else np.zeros((0, 2))
        sensor = np.asarray(sensor_xy, dtype=float)[:2]
        M = len(legs)
        # 1) dự đoán vị trí hai chân của mỗi track
        slots = []
        for tr in self.tracks:
            dt = max(0.0, t - tr.t)
            tr.pred_left, tr.pred_right = self._predict_legs(tr, dt)
            slots += [tr.pred_left, tr.pred_right]
        assigned = {}                                     # (track index, 0/1) -> leg index
        used = set()
        if self.tracks and M:
            S = np.array(slots)
            cost = ((S[:, None, :] - legs[None, :, :]) ** 2).sum(-1)
            gates = np.repeat([(p.leg_gate + p.swing_speed * max(0.0, t - tr.t)) ** 2 for tr in self.tracks], 2)
            big = 1e6
            cost = np.where(cost <= gates[:, None], cost, big)
            rows, cols = linear_sum_assignment(cost)
            for r, c in zip(rows, cols):
                if cost[r, c] < big:
                    assigned[(r // 2, r % 2)] = c
                    used.add(c)
        # 1b) track chỉ nhận một chân: tìm chân thứ hai còn tự do trong tầm với của chân đã ghép (ràng buộc ghép
        #     cặp hai chân). Ở 7-10 Hz chân vung ~0.3 m mỗi scan nên cổng quanh vị trí dự đoán hay bỏ sót nó.
        if self.tracks and M:
            for i, tr in enumerate(self.tracks):
                got = [assigned.get((i, 0)), assigned.get((i, 1))]
                if (got[0] is None) == (got[1] is None):
                    continue
                k = 0 if got[0] is not None else 1
                anchor = legs[got[k]]
                hid_pred = tr.pred_right if k == 0 else tr.pred_left
                best, best_d = None, np.inf
                for j in range(M):
                    if j in used:
                        continue
                    sep = float(np.linalg.norm(legs[j] - anchor))
                    if not (p.min_pair_sep <= sep <= p.max_pair_sep):
                        continue
                    dj = float(np.linalg.norm(legs[j] - hid_pred))
                    if dj < best_d:
                        best, best_d = j, dj
                if best is not None and best_d <= p.max_pair_sep:
                    assigned[(i, 1 - k)] = best
                    used.add(best)
        # 2) cập nhật từng track
        for i, tr in enumerate(self.tracks):
            dt = max(0.0, t - tr.t)
            li, ri = assigned.get((i, 0)), assigned.get((i, 1))
            tr.yaw_prev = float(tr.kf.x[2])
            tr.kf.predict(dt)
            tr.t = t
            if li is not None and ri is not None and \
                    np.linalg.norm(legs[li] - legs[ri]) > p.max_pair_sep:
                # Hai "chân" quá xa nhau: chỉ giữ cái khớp dự đoán tốt hơn.
                if np.linalg.norm(legs[li] - tr.pred_left) <= np.linalg.norm(legs[ri] - tr.pred_right):
                    used.discard(ri)
                    ri = None
                else:
                    used.discard(li)
                    li = None
            if li is None and ri is None:
                tr.n_legs = 0
                continue
            L, R = self._label(tr, None if li is None else legs[li], None if ri is None else legs[ri])
            self._update(tr, t, dt, L, R, sensor)
        # 3) chân chưa dùng -> ghép cặp thành người mới (bài: chỉ khởi tạo khi thấy đủ hai chân)
        free = [j for j in range(M) if j not in used]
        if len(free) >= 2:
            self._spawn(t, legs, free, sensor)
        # 4) dọn
        self._prune(t)
        return self.poses()

    def _label(self, tr: _Track, L, R):
        """Gán nhãn trái/phải. Ghép theo vị trí dự đoán (bài dùng láng giềng gần nhất) dễ đổi nhãn khi chân vung
        ~0.3 m giữa hai scan ở mặt quét thấp, nên ưu tiên thứ tự NGANG trong hệ người: chân trái luôn ở bên trái
        (bài cũng giả thiết người không bắt chéo chân). Chỉ dùng dự đoán khi hai chân gần như thẳng hàng dọc."""
        th = tr.yaw_prev
        left_axis = np.array([-math.sin(th), math.cos(th)])
        margin = self.p.label_lat_margin
        if L is not None and R is not None:
            lat = float(np.dot(L - R, left_axis))
            if lat < -margin:
                return R, L
            if lat > margin:
                return L, R
            keep = np.sum((L - tr.pred_left) ** 2) + np.sum((R - tr.pred_right) ** 2)
            swap = np.sum((R - tr.pred_left) ** 2) + np.sum((L - tr.pred_right) ** 2)
            return (L, R) if keep <= swap else (R, L)
        vis = L if L is not None else R
        ctr = 0.5 * (tr.pred_left + tr.pred_right)
        lat = float(np.dot(vis - ctr, left_axis))
        if abs(lat) > 0.5 * margin:
            is_left = lat > 0
        else:
            is_left = np.sum((vis - tr.pred_left) ** 2) <= np.sum((vis - tr.pred_right) ** 2)
        return (vis, None) if is_left else (None, vis)

    def _update(self, tr: _Track, t: float, dt: float, L, R, sensor):
        p = self.p
        two = L is not None and R is not None
        if two:
            tr.occl_time = 0.0
            tr.n_legs = 2
        else:
            # Một chân bị che: chân thấy được tịnh tiến chân kia theo cùng sai lệch dự đoán; chân khuất bị hút
            # về tâm vùng khuất R_o (cách chân thấy được một W0 dọc tia từ LiDAR), càng che lâu càng hút mạnh.
            tr.occl_time += dt
            tr.n_legs = 1
            if L is not None:
                vis, vis_pred, hid_pred = L, tr.pred_left, tr.pred_right
            else:
                vis, vis_pred, hid_pred = R, tr.pred_right, tr.pred_left
            innov = vis - vis_pred
            n_in = float(np.linalg.norm(innov))
            if n_in > 0.2:                      # sai lệch lớn thường do chân vung, không phải cả người dịch
                innov = innov * (0.2 / n_in)
            hid = hid_pred + innov
            sl = vis - sensor
            dsl = float(np.linalg.norm(sl))
            if dsl > 1e-3:
                ro = sensor + sl * (dsl + tr.w0) / dsl
                # Chỉ hút khi chân khuất thật sự nằm sau chân thấy được (cùng phương nhìn, xa hơn).
                ang = abs(wrap(math.atan2(*(hid - sensor)[::-1]) - math.atan2(sl[1], sl[0])))
                if ang < 2.5 * 0.06 / dsl + 0.05 and np.linalg.norm(hid - sensor) > dsl:
                    alpha = math.exp(-tr.occl_time / p.occl_tau)
                    hid = alpha * hid + (1 - alpha) * ro
            if L is not None:
                R = hid
            else:
                L = hid
        tr.left, tr.right = np.asarray(L, float), np.asarray(R, float)
        tr.last_seen = t
        tr.hits += 1
        if tr.hits >= p.confirm_hits:
            tr.confirmed = True

        # Như mã tác giả: số gia tính so với hướng HẬU NGHIỆM của bước trước (không phải hướng dự đoán). Nếu tính
        # so với dự đoán thì ở vùng "đi thẳng" (số gia 0) đo = dự đoán, KF không bao giờ hãm θ̇ -> vọt lố khi rẽ.
        th = tr.yaw_prev
        c, s = math.cos(th), math.sin(th)
        d = tr.right - tr.left
        a, b = c * d[0] + s * d[1], -s * d[0] + c * d[1]      # d trong hệ người
        if two:
            # Hiệu chỉnh W0 theo người: trung vị thành phần ngang trong calib_time giây đầu (bài dùng trung bình
            # khoảng cách hai chân; thành phần ngang không bị phóng to khi người đang bước).
            # Chỉ lấy mẫu khi người đứng (tốc độ tâm nhỏ, hai chân ngang hàng): giống bài, người dùng đứng trước robot
            # lúc khởi tạo. Lấy mẫu khi đang bước thì độ mở bước và sai số hướng làm W0 phình to.
            prev = tr.leg_hist[-1] if tr.leg_hist else None
            legs_still = prev is not None and max(np.linalg.norm(tr.left - prev[:2]),
                                                  np.linalg.norm(tr.right - prev[2:])) < 0.04
            if not tr.calibrated and legs_still and abs(a) < 0.1:
                tr.calib.append(float(np.hypot(a, b)))
            if not tr.calibrated and tr.calib:
                # Trung vị chạy ngay từ khung đầu (người xuất hiện khi đang đi, không đứng chờ 3 s như trong bài),
                # chốt lại sau calib_time giây.
                tr.w0 = float(np.clip(np.median(tr.calib), p.step_width_min, p.step_width_max))
                if t - tr.t_start >= p.calib_time and len(tr.calib) >= 5:
                    tr.calibrated = True
        tr.lat_hist.append(b)
        tr.leg_hist.append(np.r_[tr.left, tr.right])
        # Vận tốc dùng cho các luật theo hướng đi: hồi quy tuyến tính tâm người trong vel_window giây (khung chỉ
        # thấy một chân có trọng số thấp vì tâm suy từ chân khuất). Ổn định hơn nhiều so với vận tốc KF, vốn giật
        # mạnh khi chân bị che với nhiễu ±3 cm của C1.
        ctr_m = 0.5 * (tr.left + tr.right)
        tr.ctr_hist.append((t, ctr_m[0], ctr_m[1], 1.0 if two else 0.25))
        while len(tr.ctr_hist) > 3 and t - tr.ctr_hist[0][0] > p.vel_window:
            tr.ctr_hist.popleft()
        vx, vy = robust_velocity(tr.ctr_hist)
        w = tr.kf.x[5]
        speed = math.hypot(vx, vy)
        if speed > p.moved_speed and tr.hits > p.confirm_hits:
            tr.moved = True

        # Dung sai vùng thích nghi (theo mã tác giả): bước ngang dao động mạnh -> siết tol_x.
        tol_x, tol_y = p.tol_x_max, p.tol_y
        if len(tr.lat_hist) >= 10 and np.var(tr.lat_hist) * len(tr.lat_hist) > 0.015 and two:
            tol_x = p.tol_x_min
        # Đang xoay tại chỗ (θ̇ lớn, ít tịnh tiến): thu hẹp vùng chết, nếu không hướng ước lượng trễ ~35-40°
        # (vùng "đứng yên"/"đi thẳng" nuốt hết số gia khi hai chân xoay cứng theo thân).
        if abs(w) > 0.6 and (tr.zone in (TURN_IN_PLACE, STAND, UNKNOWN) or speed < 0.3):
            tol_x, tol_y = (p.tol_x_max / 2, p.tol_y / 2) if not two else (p.tol_x_min / 2, p.tol_y / 5)
        if two:
            inc, zone = orientation_increment(a, b, tr.w0, tol_x, tol_y, p.tol_turn, p.r_unknown_ratio * tr.w0)
        else:
            # Một chân bị che: vector hai chân là suy diễn, không dùng để đổi hướng (chỉ giữ hướng, nhiễu đo lớn).
            inc, zone = 0.0, (tr.zone if tr.zone in (STRAIGHT, SLIGHT_TURN, SIDEWAYS) else STAND)
        if zone == STAND:
            fwd = c * vx + s * vy
            lat = -s * vx + c * vy
            if abs(lat) > 0.1 and abs(lat) > abs(fwd):
                zone = SIDEWAYS
        tr.zone = zone
        lim = p.max_yaw_rate_step * max(dt, 1e-3)
        inc = float(np.clip(p.zone_gain * inc, -lim, lim))
        pseudo = th + inc

        # Hiệu chỉnh khi đứng yên: kéo về pháp tuyến của vector hai chân (chọn chiều gần hướng hiện tại).
        if len(tr.leg_hist) >= 10:
            hist = np.array(tr.leg_hist)
            still = float(np.abs(hist[-1] - hist.mean(0)).sum())
            still_w = 1.0 / (1.0 + 5.0 * (10.0 * still * still) ** 3)
            perp = math.atan2(-d[1], -d[0])           # hướng của (L - R)
            g1, g2 = wrap(perp + math.pi / 2 - pseudo), wrap(perp - math.pi / 2 - pseudo)
            pseudo += p.static_gain * still_w * (g1 if abs(g1) < abs(g2) else g2)
        # Hiệu chỉnh theo hướng vận tốc khi đi nhanh về phía trước (không áp dụng khi đi ngang).
        if speed > p.vel_min and zone != SIDEWAYS:
            vdir = math.atan2(vy, vx)
            g1, g2 = wrap(vdir - pseudo), wrap(vdir + math.pi - pseudo)
            gap = g1 if abs(g1) < abs(g2) else g2
            fwd = abs(c * vx + s * vy)
            if abs(gap) < math.pi / 9 and fwd > 0.2 and two:
                pseudo += min(0.5, p.vel_gain * speed * speed) * gap
        # Gỡ nhập nhằng trước/sau lúc khởi tạo: hướng ngược vận tốc đủ lâu -> lật 180° và đổi nhãn trái/phải.
        # Trong flip_window giây đầu: tối đa một lần. Về sau đi lùi (kịch bản 1 của bài) là hợp lệ nên chỉ lật khi
        # người đi nhanh hơn tốc độ lùi bình thường (late_flip_speed) và ngược hướng liên tục late_flip_time giây:
        # trường hợp hai chân bị đổi nhãn lúc che nhau làm hướng kẹt ngược 180°.
        # Người đứng yên đủ lâu ngay sau khi xuất hiện thì giữ giả thiết "quay mặt về robot" của bài (như người dùng
        # đứng chờ robot), không lật nữa; người xuất hiện khi đang đi thì hướng vận tốc đáng tin hơn giả thiết đó.
        if t - tr.t_start <= p.flip_window and not tr.moved and speed < 0.15:
            tr.still_time += dt
            if tr.still_time >= p.still_lock_time:
                tr.flipped = True
        early = not tr.flipped and t - tr.t_start <= p.flip_window
        late = t - tr.t_start > p.flip_window
        need = p.flip_time if early else p.late_flip_time
        if (early and speed > p.flip_speed or late and two and speed > p.late_flip_speed) and zone != SIDEWAYS and \
                abs(wrap(math.atan2(vy, vx) - th)) > p.flip_angle:
            tr.flip_acc += dt
            if tr.flip_acc >= need:
                tr.kf.x[2] = wrap(tr.kf.x[2] + math.pi)
                tr.kf.x[5] = 0.0
                tr.left, tr.right = tr.right, tr.left
                pseudo = wrap(pseudo + math.pi)
                tr.flip_acc = 0.0
                tr.flipped = True
                tr.gait_hist.clear()
                tr.lat_hist.clear()
        elif late:
            tr.flip_acc = max(0.0, tr.flip_acc - 0.5 * dt)   # tốc độ đi bộ dao động quanh ngưỡng: giảm dần, không xóa
        else:
            tr.flip_acc = 0.0

        center = 0.5 * (tr.left + tr.right)
        # Một chân: lúc đầu bỏ hẳn số đo hướng để KF tiếp tục quay theo θ̇ đang có (xoay tại chỗ hay bị che một
        # nửa vòng), che lâu hơn occl_coast_time thì giữ hướng cũ với nhiễu lớn như mã tác giả.
        if two:
            sig_th = p.meas_sigma_th
        elif tr.occl_time < p.occl_coast_time:
            sig_th = 10.0
        else:
            sig_th = p.meas_sigma_th_one_leg
        sig_xy = p.meas_sigma_xy if two else p.one_leg_xy_factor * p.meas_sigma_xy
        tr.kf.update(np.array([center[0], center[1], pseudo]), np.array([sig_xy ** 2, sig_xy ** 2, sig_th ** 2]))
        # Mở rộng so với bài: robot điều hướng không luôn đứng trước mặt người như robot đi-trước-người của tác giả,
        # nên hay nhìn người từ bên hông, khi đó hai chân che nhau liên tục và phân vùng hầu như không có số đo.
        # Người đi nhanh (> vel_meas_speed) gần như luôn đi về phía trước, nên thêm một số đo hướng = hướng vận tốc
        # (hoặc ngược lại nếu đang lùi), nhiễu giảm theo tốc độ. Vùng 100-130° là nhập nhằng -> bỏ qua.
        if speed > p.vel_meas_speed and len(tr.ctr_hist) >= 5:
            vdir = math.atan2(vy, vx)
            gap = abs(wrap(vdir - tr.kf.x[2]))
            z = vdir if gap <= math.radians(100) else (wrap(vdir + math.pi) if gap >= math.radians(130) else None)
            if z is not None:
                sig = p.vel_meas_sigma * p.vel_meas_speed / speed
                tr.kf.update_yaw(z, sig * sig)
        # Lưu L_p (thành phần dọc của R - L theo hướng sau cập nhật) cho mô hình dáng đi.
        th2 = tr.kf.x[2]
        tr.gait_hist.append((t, math.cos(th2) * d[0] + math.sin(th2) * d[1]))
        n_win = len(tr.gait_hist)
        while n_win > 8 and tr.gait_hist[-1][0] - tr.gait_hist[0][0] > p.gait_window:
            tr.gait_hist.popleft()
            n_win -= 1

    def _spawn(self, t: float, legs: np.ndarray, free: list, sensor: np.ndarray):
        p = self.p
        F = legs[free]
        D = np.linalg.norm(F[:, None] - F[None], axis=-1)
        np.fill_diagonal(D, np.inf)
        D[(D < p.min_pair_sep) | (D > p.max_pair_sep)] = np.inf
        taken = set()
        centers = np.array([tr.kf.x[:2] for tr in self.tracks]).reshape(-1, 2)
        for flat in np.argsort(D, axis=None):
            i, j = np.unravel_index(flat, D.shape)
            if not np.isfinite(D[i, j]):
                break
            if i in taken or j in taken or i >= j:
                continue
            c = 0.5 * (F[i] + F[j])
            if len(centers) and np.min(np.linalg.norm(centers - c, axis=1)) < p.new_track_clearance:
                continue
            # Hướng ban đầu: vuông góc với hai chân, quay về phía robot (giả thiết của bài, người đứng). Nếu hai chân
            # đang mở rộng như khi sải bước (> stride_init_sep) thì vector hai chân gần với hướng đi hơn.
            d = F[j] - F[i]
            yaw = math.atan2(d[1], d[0]) + (0.0 if np.linalg.norm(d) > p.stride_init_sep else math.pi / 2)
            to_robot = math.atan2(*(sensor - c)[::-1])
            if abs(wrap(yaw - to_robot)) > math.pi / 2:
                yaw = wrap(yaw + math.pi)
            # Chân phải nằm bên phải hướng nhìn.
            right_dir = np.array([math.sin(yaw), -math.cos(yaw)])
            L, R = (F[i], F[j]) if np.dot(F[j] - F[i], right_dir) > 0 else (F[j], F[i])
            kf = PoseKF(c[0], c[1], yaw, p.sigma_acc_xy, p.sigma_acc_th)
            self.tracks.append(_Track(id=self._next_id, kf=kf, left=L.copy(), right=R.copy(), t=t, t_start=t,
                                      w0=p.step_width, last_seen=t))
            self._next_id += 1
            taken.update((i, j))
            centers = np.vstack([centers, c])

    def _prune(self, t: float):
        p = self.p
        keep = []
        for tr in self.tracks:
            if not tr.confirmed and t - tr.last_seen > p.tentative_timeout:
                continue
            if t - tr.last_seen > p.max_coast:
                continue
            keep.append(tr)
        # Gộp track trùng (giữ track lâu đời hơn).
        keep.sort(key=lambda k: k.id)
        out = []
        for tr in keep:
            if any(np.linalg.norm(tr.kf.x[:2] - o.kf.x[:2]) < p.merge_dist for o in out):
                continue
            out.append(tr)
        self.tracks = out

    def poses(self, confirmed_only: bool = False) -> list[PersonPose]:
        out = []
        for tr in self.tracks:
            if confirmed_only and not tr.confirmed:
                continue
            x = tr.kf.x
            out.append(PersonPose(id=tr.id, x=float(x[0]), y=float(x[1]), yaw=float(x[2]), vx=float(x[3]),
                                  vy=float(x[4]), yaw_rate=float(x[5]), yaw_std=float(math.sqrt(tr.kf.P[2, 2])),
                                  left=tr.left.copy(), right=tr.right.copy(), n_legs=tr.n_legs, zone=tr.zone,
                                  confirmed=tr.confirmed, moved=tr.moved, step_width=tr.w0))
        return out


def dataclass_overrides(obj, get):
    """Gán các trường của dataclass từ hàm get(name, default) (dùng cho tham số ROS)."""
    for f in fields(obj):
        cur = getattr(obj, f.name)
        val = get(f.name, cur)
        setattr(obj, f.name, type(cur)(val))
    return obj
