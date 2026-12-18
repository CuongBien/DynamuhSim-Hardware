# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/tracking.py
"""Bộ bám vết người trong frame toàn cục (odom): Kalman vận tốc không đổi + Hungarian.

Thuần numpy/scipy, không phụ thuộc ROS. Camera khởi tạo và xác nhận track; LiDAR chỉ cập nhật
track ĐÃ xác nhận (giữ track khi người ở quá gần camera hoặc ra khỏi FOV).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

H = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])


@dataclass
class TrackerParams:
    sigma_acc: float = 1.0          # nhiễu gia tốc (m/s^2) của mô hình CV
    meas_base: float = 0.05         # sigma đo camera = base + quad * d^2 (m)
    meas_quad: float = 0.02
    lidar_sigma: float = 0.06
    gate_chi2: float = 9.21         # chi2(2 bậc tự do) 99%
    lidar_gate: float = 0.4         # m, khoảng cách tối đa cụm LiDAR - vị trí dự đoán
    confirm_hits: int = 3
    tentative_timeout: float = 0.4  # xóa track chưa xác nhận nếu im lặng quá lâu
    max_coast: float = 0.6          # xóa nếu không có bất kỳ cập nhật nào
    max_lidar_only: float = 3.0     # xóa nếu camera không thấy quá lâu (tránh bám đồ vật)
    init_vel_sigma: float = 1.0


@dataclass
class Track:
    id: int
    x: np.ndarray
    P: np.ndarray
    t: float
    hits: int = 1
    confirmed: bool = False
    last_update: float = 0.0
    last_camera: float = 0.0
    source: int = 0
    conf: float = 0.0
    history: list = field(default_factory=list)
    keypoints: np.ndarray | None = None   # Hướng C: keypoint 3D [J, 3] của lần camera gần nhất
    keypoints_t: float = -1.0
    # Hướng thân từ leg_pose_tracker (LiDAR 2D, Gao et al.): rad trong frame của tracker.
    yaw: float = 0.0
    yaw_rate: float = 0.0
    yaw_std: float = 0.0
    yaw_t: float = -1.0


class Tracker:
    def __init__(self, params: TrackerParams | None = None):
        self.p = params or TrackerParams()
        self.tracks: list[Track] = []
        self._next_id = 1

    # -------------------------------------------------------------- KF
    def _F_Q(self, dt: float):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.p.sigma_acc ** 2
        d2, d3, d4 = dt * dt, dt ** 3 / 2.0, dt ** 4 / 4.0
        Q = q * np.array([[d4, 0, d3, 0], [0, d4, 0, d3], [d3, 0, d2, 0], [0, d3, 0, d2]])
        return F, Q

    def _predict(self, tr: Track, t: float):
        dt = t - tr.t
        if dt <= 0:
            return
        F, Q = self._F_Q(dt)
        tr.x = F @ tr.x
        tr.P = F @ tr.P @ F.T + Q
        tr.t = t

    @staticmethod
    def _update(tr: Track, z: np.ndarray, sigma: float):
        R = np.eye(2) * sigma ** 2
        y = z - H @ tr.x
        S = H @ tr.P @ H.T + R
        K = tr.P @ H.T @ np.linalg.inv(S)
        tr.x = tr.x + K @ y
        tr.P = (np.eye(4) - K @ H) @ tr.P

    def predicted_state(self, tr: Track, t: float) -> np.ndarray:
        dt = max(0.0, t - tr.t)
        F, _ = self._F_Q(dt)
        return F @ tr.x

    # -------------------------------------------------------------- đo đạc
    def update_camera(self, t: float, positions: np.ndarray, ranges: np.ndarray, confs=None,
                      keypoints=None):
        """keypoints [N, J, 3] (tùy chọn, Hướng C) đi theo detection được ghép vào track."""
        positions = np.asarray(positions, dtype=float).reshape(-1, 2)
        ranges = np.asarray(ranges, dtype=float).reshape(-1)
        confs = np.ones(len(positions)) if confs is None else np.asarray(confs, dtype=float)
        sig = self.p.meas_base + self.p.meas_quad * ranges ** 2
        for tr in self.tracks:
            self._predict(tr, t)
        n_t, n_d = len(self.tracks), len(positions)
        assigned = set()
        if n_t and n_d:
            cost = np.full((n_t, n_d), 1e6)
            for i, tr in enumerate(self.tracks):
                S0 = H @ tr.P @ H.T
                for j in range(n_d):
                    y = positions[j] - H @ tr.x
                    S = S0 + np.eye(2) * sig[j] ** 2
                    m2 = float(y @ np.linalg.solve(S, y))
                    if m2 <= self.p.gate_chi2:
                        cost[i, j] = m2
            rows, cols = linear_sum_assignment(cost)
            for i, j in zip(rows, cols):
                if cost[i, j] >= 1e6:
                    continue
                tr = self.tracks[i]
                self._update(tr, positions[j], sig[j])
                tr.hits += 1
                tr.last_update = tr.last_camera = t
                tr.source = 0
                tr.conf = float(confs[j])
                if keypoints is not None:
                    tr.keypoints, tr.keypoints_t = np.asarray(keypoints[j], dtype=float), t
                if tr.hits >= self.p.confirm_hits:
                    tr.confirmed = True
                assigned.add(j)
        for j in range(n_d):
            if j in assigned:
                continue
            P = np.diag([sig[j] ** 2, sig[j] ** 2, self.p.init_vel_sigma ** 2, self.p.init_vel_sigma ** 2])
            self.tracks.append(Track(id=self._next_id, x=np.array([*positions[j], 0.0, 0.0]), P=P,
                                     t=t, last_update=t, last_camera=t, conf=float(confs[j]),
                                     keypoints=None if keypoints is None else np.asarray(keypoints[j], float),
                                     keypoints_t=t if keypoints is not None else -1.0))
            self._next_id += 1
        self._prune(t)

    def update_lidar(self, t: float, centroids: np.ndarray):
        """Cập nhật track đã xác nhận mà camera không thấy gần đây bằng tâm cụm LiDAR gần nhất."""
        centroids = np.asarray(centroids, dtype=float).reshape(-1, 2)
        if not len(centroids):
            self._prune(t)
            return
        used = set()
        for tr in sorted(self.tracks, key=lambda k: k.last_camera, reverse=True):
            if not tr.confirmed or t - tr.last_camera < 0.15:
                continue
            self._predict(tr, t)
            d = np.linalg.norm(centroids - tr.x[:2], axis=1)
            for j in np.argsort(d):
                if d[j] > self.p.lidar_gate:
                    break
                if j in used:
                    continue
                self._update(tr, centroids[j], self.p.lidar_sigma)
                tr.last_update = t
                tr.source = 1
                used.add(j)
                break
        self._prune(t)

    def update_orientation(self, t: float, positions: np.ndarray, yaws, yaw_rates, yaw_stds, gate: float = 0.5):
        """Gắn hướng thân (từ leg_pose_tracker) vào track gần nhất trong cổng ``gate`` (m), ghép Hungarian.

        Không đổi trạng thái vị trí/vận tốc: vị trí từ LiDAR đã đi qua update_lidar.
        """
        positions = np.asarray(positions, dtype=float).reshape(-1, 2)
        conf = self.confirmed()
        if not len(positions) or not conf:
            return
        P = np.array([self.predicted_state(tr, t)[:2] for tr in conf])
        D = np.linalg.norm(P[:, None, :] - positions[None, :, :], axis=-1)
        cost = np.where(D <= gate, D, 1e6)
        rows, cols = linear_sum_assignment(cost)
        for i, j in zip(rows, cols):
            if cost[i, j] >= 1e6:
                continue
            tr = conf[i]
            tr.yaw, tr.yaw_rate, tr.yaw_std, tr.yaw_t = float(yaws[j]), float(yaw_rates[j]), float(yaw_stds[j]), t

    def _prune(self, t: float):
        keep = []
        for tr in self.tracks:
            if not tr.confirmed and t - tr.last_update > self.p.tentative_timeout:
                continue
            if t - tr.last_update > self.p.max_coast:
                continue
            if t - tr.last_camera > self.p.max_lidar_only:
                continue
            keep.append(tr)
        self.tracks = keep

    def confirmed(self):
        return [tr for tr in self.tracks if tr.confirmed]
