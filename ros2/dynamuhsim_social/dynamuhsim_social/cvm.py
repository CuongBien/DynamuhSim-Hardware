"""Dự báo quỹ đạo người bằng Constant Velocity Model (Schöller et al., RA-L 2020), thuần numpy.

Ported from AI4Robotics@62cee62:ros/socialpred/socialpred/{cvm.py, geometry.py}. Chỉ giữ CVM, đúng như bài
Winding Through (Mavrogiannis et al., RA-L 2023) dùng CVM để dự báo người. Không port các backend học sâu
(SocialVAE, MoFlow, Social-Transmotion) và conformal.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


# ------------------------------------------------------------------ lấy mẫu lại lên lưới thời gian
def history_grid(t_now: float, dt: float, n: int) -> np.ndarray:
    """Các mốc t_now-(n-1)dt, ..., t_now (tăng dần)."""
    return t_now - dt * np.arange(n - 1, -1, -1, dtype=float)


def resample(times, xy, t_query, max_gap: float) -> np.ndarray | None:
    """Nội suy tuyến tính một track tại các mốc t_query (tăng dần).

    Trả None nếu cần ngoại suy hoặc nếu hai mẫu kẹp quanh một mốc cách nhau quá max_gap (track bị đứt).
    """
    times = np.asarray(times, dtype=float)
    xy = np.asarray(xy, dtype=float)
    tq = np.asarray(t_query, dtype=float)
    if len(times) < 2 or len(tq) == 0:
        return None
    if tq[0] < times[0] - 1e-6 or tq[-1] > times[-1] + 1e-6:
        return None
    idx = np.searchsorted(times, tq, side="left").clip(1, len(times) - 1)
    gaps = times[idx] - times[idx - 1]
    if np.any(gaps > max_gap + 1e-9):
        return None
    return np.stack([np.interp(tq, times, xy[:, k]) for k in range(2)], axis=-1)


def resample_window(times, xy, t_now: float, dt: float, n: int, max_gap: float):
    return resample(times, xy, history_grid(t_now, dt, n), max_gap)


def available_steps(times, t_now: float, dt: float, max_gap: float, n_max: int) -> int:
    """Số bước dài nhất (<= n_max, >= 2 mới có ích) lấy mẫu lại được mà không ngoại suy."""
    for n in range(n_max, 1, -1):
        if resample(times, np.zeros((len(times), 2)), history_grid(t_now, dt, n), max_gap) is not None:
            return n
    return 0


# ------------------------------------------------------------------ CVM
@dataclass
class CVMParams:
    dt: float = 0.4          # lưới dự báo (s), cùng lưới với AI4Robotics
    obs_len: int = 8         # số bước lịch sử tối đa xét
    pred_len: int = 12       # 12 x 0.4 = 4.8 s
    fit_len: int = 3         # số điểm cuối dùng hồi quy vận tốc
    max_gap: float = 0.5     # s, track đứt nếu hai mẫu liên tiếp cách nhau hơn
    min_span: float = 0.4    # s, lịch sử tối thiểu để dự báo
    max_track_age: float = 0.3  # s, bỏ track không được cập nhật trong khoảng này


def cvm_predict(window: np.ndarray, pred_len: int, fit_len: int = 3) -> np.ndarray:
    """window [T, 2] (hàng cuối = hiện tại, lưới dt) -> tương lai [pred_len, 2], không gồm vị trí hiện tại.

    Hồi quy tuyến tính vận tốc (m/bước) trên fit_len điểm cuối, neo tại vị trí cuối.
    """
    w = np.asarray(window, dtype=float).reshape(-1, 2)
    k = min(max(2, fit_len), len(w))
    seg = w[-k:]
    tc = np.arange(k, dtype=float)
    tc -= tc.mean()
    v = (seg * tc[:, None]).sum(0) / (tc @ tc)
    steps = np.arange(1, pred_len + 1, dtype=float)
    return w[-1][None, :] + v[None, :] * steps[:, None]


def predict_tracks(hist: dict, t_now: float, p: CVMParams) -> dict:
    """hist: {id: [(t, x, y), ...] tăng dần theo t}. Trả {id: (hiện_tại [2], tương_lai [H, 2])}.

    Track quá cũ (> max_track_age) hoặc lịch sử ngắn hơn min_span thì bỏ qua (không dự báo bừa).
    """
    out = {}
    for tid, rows in hist.items():
        arr = np.asarray(rows, dtype=float).reshape(-1, 3)
        if len(arr) < 2 or t_now - arr[-1, 0] > p.max_track_age:
            continue
        times, xy = arr[:, 0], arr[:, 1:]
        t_ref = min(t_now, times[-1])
        n = available_steps(times, t_ref, p.dt, p.max_gap, p.obs_len)
        if n < 2 or (n - 1) * p.dt < p.min_span - 1e-6:
            continue
        w = resample_window(times, xy, t_ref, p.dt, n, p.max_gap)
        if w is None:
            continue
        out[tid] = (w[-1], cvm_predict(w, p.pred_len, p.fit_len))
    return out
