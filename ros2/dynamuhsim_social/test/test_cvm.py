"""CVM: dự báo vận tốc không đổi, bỏ track cũ / ngắn."""
import numpy as np

from dynamuhsim_social.cvm import CVMParams, cvm_predict, predict_tracks


def test_cvm_extrapolates_constant_velocity():
    w = np.array([[0.0, 0.0], [0.4, 0.0], [0.8, 0.0]])  # 0.4 m mỗi bước
    fut = cvm_predict(w, pred_len=3, fit_len=3)
    assert np.allclose(fut, [[1.2, 0.0], [1.6, 0.0], [2.0, 0.0]])


def test_predict_tracks_uses_grid_and_skips_stale_or_short():
    p = CVMParams()
    # Người đi 1 m/s theo +x, mẫu 10 Hz trong 1 s.
    rows = [(0.1 * k, 0.1 * k, 2.0) for k in range(11)]
    hist = {
        1: rows,
        2: [(0.9, 0.0, 0.0), (1.0, 0.0, 0.0)],   # lịch sử 0.1 s < min_span
        3: [(0.0, 5.0, 5.0), (0.3, 5.0, 5.0)],   # cũ: lần cuối 0.3 s, t_now = 1.0
    }
    out = predict_tracks(hist, 1.0, p)
    assert set(out) == {1}
    cur, fut = out[1]
    assert np.allclose(cur, [1.0, 2.0])
    assert fut.shape == (p.pred_len, 2)
    assert np.allclose(fut[0], [1.0 + 1.0 * p.dt, 2.0], atol=1e-6)
    assert np.allclose(fut[-1], [1.0 + 1.0 * p.dt * p.pred_len, 2.0], atol=1e-6)
