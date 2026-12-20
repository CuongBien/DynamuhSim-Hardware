#!/usr/bin/env python3
"""Sinh hình minh họa cho Chương 5 báo cáo (nhánh codex/e09-depth-stgcnn-mppi-roomnum).

Chạy từ gốc repo:
    python3 docs/report_ch5/make_figures_ch5.py                 # tất cả hình không cần dữ liệu robot
    python3 docs/report_ch5/make_figures_ch5.py --map ~/maps/school_corridor_v2.yaml \
        --keepout ~/maps/school_corridor_v2_keepout.yaml --rooms ~/maps/e2_tang1_01_rooms.yaml

Ảnh PNG (300 dpi) được ghi vào docs/report_ch5/figures/. Mỗi hàm fig_* ghi rõ hình đó
đặt ở mục nào của báo cáo. Hình 5.4 dùng model Social-STGCNN thật nếu có onnxruntime
(chạy bằng ~/.local/share/dynamuhsim/stgcnn-venv/bin/python trên Jetson); nếu không,
script vẽ bằng dự báo vận tốc không đổi và ghi rõ điều đó trên hình.
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import matplotlib.ticker  # noqa: E402,F401
import numpy as np  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / "figures"
SOCIAL = ROOT / "ros2/mecanum_social_grid"
sys.path.insert(0, str(SOCIAL / "scripts"))

# Bảng màu: 3 slot đầu của palette tham chiếu (đã kiểm định CVD), chữ dùng màu chữ trung tính.
C1, C2, C3 = "#257de0", "#f47230", "#00b894"
INK, INK2, GRID, SURF = "#191919", "#666666", "#d9d9d9", "#ffffff"
FILL = {"sensor": "#e8f1fc", "ai": "#fdeee5", "nav": "#e5f7f3", "safe": "#f2f2f2"}

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": INK2,
    "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.spines.top": False, "axes.spines.right": False, "savefig.dpi": 300,
    "savefig.bbox": "tight", "figure.facecolor": SURF,
})


def vn(*axes, x=True):
    """Dấu phẩy thập phân kiểu Việt Nam trên trục số (x=False giữ nhãn danh mục trục x)."""
    from matplotlib.ticker import FuncFormatter
    f = FuncFormatter(lambda v, _: f"{v:g}".replace(".", ","))
    for ax in axes:
        if x:
            ax.xaxis.set_major_formatter(f)
        ax.yaxis.set_major_formatter(f)


def save(fig, name):
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / name
    fig.savefig(path)
    plt.close(fig)
    print("->", path.relative_to(ROOT))


# ---------------------------------------------------------------- tiện ích vẽ sơ đồ
def box(ax, x, y, w, h, text, kind="ai", size=9):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08",
                                fc=FILL[kind], ec=INK2, lw=1))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=size, color=INK,
            linespacing=1.35)
    return (x, y, w, h)


def arrow(ax, a, b, label=None, side="r", dy=0.0, style="-|>"):
    """Nối từ cạnh phải của a sang cạnh trái của b (side='r') hoặc đáy->đỉnh (side='d')."""
    if side == "r":
        p, q = (a[0] + a[2], a[1] + a[3] / 2 + dy), (b[0], b[1] + b[3] / 2 + dy)
    elif side == "d":
        p, q = (a[0] + a[2] / 2, a[1]), (b[0] + b[2] / 2, b[1] + b[3])
    else:  # 'u'
        p, q = (a[0] + a[2] / 2, a[1] + a[3]), (b[0] + b[2] / 2, b[1])
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=11, color=INK2, lw=1))
    if label:
        ax.text((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + 0.12, label, ha="center", va="bottom",
                fontsize=7.5, color=INK2, style="italic")


def canvas(w, h, xmax, ymax):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(0, xmax)
    ax.set_ylim(0, ymax)
    ax.axis("off")
    return fig, ax


def legend_kinds(ax, items, y):
    x = 0.1
    for kind, label in items:
        ax.add_patch(Rectangle((x, y), 0.25, 0.18, fc=FILL[kind], ec=INK2, lw=0.8))
        ax.text(x + 0.33, y + 0.09, label, va="center", fontsize=8, color=INK2)
        x += 0.75 + 0.085 * len(label)


# ---------------------------------------------------------------- Hình 5.2 -> mục 5.2.1
def fig_pipeline():
    """Hình 5.2 (mục 5.2.1): Kiến trúc pipeline nhận thức – dự báo – điều khiển."""
    fig, ax = canvas(12, 5.4, 12, 5.4)
    cam = box(ax, 0.1, 3.6, 1.9, 1.1, "RealSense D435i\nRGB8 + Z16 aligned\n640×480 15 FPS", "sensor")
    lid = box(ax, 0.1, 1.9, 1.9, 1.0, "RPLIDAR C1\n/scan", "sensor")
    odo = box(ax, 0.1, 0.3, 1.9,1.1, "Encoder + IMU\n(ESP32 micro-ROS)\nEKF → odom", "sensor")
    yolo = box(ax, 2.6, 3.6, 2.1, 1.1, "human_detector_node\nYOLO26n TensorRT FP16\nlớp person, conf ≥ 0,45")
    loc = box(ax, 5.3, 3.6, 2.1, 1.1, "HumanLocalizer\nROI thân + lọc depth\n→ XY trong odom")
    trk = box(ax, 8.0, 3.6, 1.8, 1.1, "Tracker\nKalman CV +\nHungarian (≤12 ID)")
    stg = box(ax, 10.2, 3.6, 1.7, 1.1, "Social-STGCNN\n8 mẫu → 12 mẫu\nTensorRT FP32")
    ras = box(ax, 10.2, 1.9, 1.7, 1.1, "raster.cu (CUDA)\n/social/grid\n13 × 120×120, 5 cm")
    mppi = box(ax, 7.4, 1.9, 2.3, 1.1, "Nav2 MPPI\n8 critic nền +\nSocialGridCritic", "nav")
    cost = box(ax, 2.6, 1.9, 2.4, 1.0, "Costmap local/global\nLiDAR + depth voxel\n+ keepout", "nav")
    amcl = box(ax, 2.6, 0.3, 2.4, 1.1, "map_server + AMCL\nmap → odom", "nav")
    safe = box(ax, 5.6, 0.3, 4.1, 1.1, "smoother → mux → CommandOwner →\ntraversability safety → Collision Monitor", "safe")
    fw = box(ax, 10.2, 0.3, 1.7, 1.1, "ESP32\nPID 4 bánh\nmecanum", "sensor")
    arrow(ax, cam, yolo, "RGB")
    arrow(ax, yolo, loc, "bbox")
    arrow(ax, loc, trk)
    arrow(ax, trk, stg)
    arrow(ax, stg, ras, side="d")
    ax.add_patch(FancyArrowPatch((10.2, 2.45), (9.7, 2.45), arrowstyle="-|>", mutation_scale=11, color=INK2))
    ax.add_patch(FancyArrowPatch((2.0, 4.0), (5.3, 3.75), arrowstyle="-|>", mutation_scale=11, color=INK2,
                                 connectionstyle="arc3,rad=0.15", ls="--"))
    ax.text(3.6, 3.35, "depth aligned", fontsize=7.5, color=INK2, style="italic")
    arrow(ax, lid, cost, "/scan")
    ax.add_patch(FancyArrowPatch((5.0, 2.4), (7.4, 2.4), arrowstyle="-|>", mutation_scale=11, color=INK2))
    arrow(ax, odo, amcl, "odom")
    ax.add_patch(FancyArrowPatch((8.55, 1.9), (8.55, 1.4), arrowstyle="-|>", mutation_scale=11, color=INK2))
    arrow(ax, safe, fw)
    legend_kinds(ax, [("sensor", "Cảm biến / phần cứng"), ("ai", "Khối AI (GPU)"),
                      ("nav", "Nav2"), ("safe", "Lớp an toàn")], 5.1)
    save(fig, "H5_02_pipeline_ai_dieu_huong.png")


# ---------------------------------------------------------------- Hình 5.3 -> mục 5.2.2
def fig_depth_roi():
    """Hình 5.3 (mục 5.2.2): Minh họa ROI thân người và lọc depth tiền cảnh (dữ liệu tổng hợp)."""
    rng = np.random.default_rng(3)
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={"width_ratios": [1, 1.25]})
    # Khung bbox giả lập trong ảnh 640×480
    x0, y0, x1, y1 = 250, 60, 390, 440
    a.add_patch(Rectangle((0, 0), 640, 480, fc="#f7f7f7", ec=GRID))
    a.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec=C1, lw=2))
    rw = 0.45 * (x1 - x0)
    cx = (x0 + x1) / 2
    ry0, ry1 = y0 + 0.18 * (y1 - y0), y0 + 0.68 * (y1 - y0)
    a.add_patch(Rectangle((cx - rw / 2, ry0), rw, ry1 - ry0, fc=C2, alpha=0.25, ec=C2, lw=1.5))
    a.text(x1 + 8, y0 + 12, "bbox YOLO (person)", color=INK, fontsize=8.5)
    a.text(x1 + 8, (ry0 + ry1) / 2, "ROI lấy mẫu depth\nrộng 45 % bbox\ny = 0,18 … 0,68", color=INK,
           fontsize=8.5, va="center")
    a.set_xlim(0, 640)
    a.set_ylim(480, 0)
    a.set_aspect("equal")
    a.set_xticks([0, 320, 640])
    a.set_yticks([0, 240, 480])
    a.set_title("a) Vùng đo trong ảnh màu 640×480", fontsize=10, color=INK, loc="left")
    # Phân bố depth: người ~1,6 m, tường phía sau ~3,4 m, vài điểm 0 (mất depth)
    person = rng.normal(1.62, 0.05, 520)
    wall = rng.normal(3.4, 0.04, 260)
    noise = rng.uniform(0.3, 6.0, 25)
    d = np.concatenate([person, wall, noise])
    d = d[(d >= 0.25) & (d <= 8.0)]
    q = np.quantile(d, 0.20)
    band = d[(d <= q + 0.45)]
    med = np.median(band)
    mad = np.median(np.abs(band - med)) * 1.4826
    keep = band[np.abs(band - med) <= max(2.5 * mad, 0.15)]
    bins = np.arange(0, 6.01, 0.05)
    b.hist(d, bins=bins, color=GRID, label="Mẫu depth hợp lệ trong ROI")
    b.hist(keep, bins=bins, color=C1, label="Cụm tiền cảnh sau lọc MAD")
    b.axvline(q, color=INK2, ls=":", lw=1)
    b.axvspan(q, q + 0.45, color=C2, alpha=0.12, lw=0)
    b.axvline(np.median(keep), color=C2, lw=2)
    b.text(np.median(keep) + 0.08, b.get_ylim()[1] * 0.9, f"median = {np.median(keep):.2f} m".replace(".", ","),
           color=INK, fontsize=8.5)
    b.text(q + 0.5, b.get_ylim()[1] * 0.6, "quantile 0,20\n+ dải 0,45 m", color=INK2, fontsize=8)
    b.text(3.45, b.get_ylim()[1] * 0.45, "tường phía sau\n(bị loại)", color=INK2, fontsize=8)
    b.set_xlabel("Độ sâu (m)")
    b.set_ylabel("Số mẫu")
    b.legend(frameon=False, fontsize=8, loc="upper right")
    vn(b)
    b.set_title("b) Tách người khỏi nền (MINH HỌA – dữ liệu tổng hợp)", fontsize=10, color=INK, loc="left")
    save(fig, "H5_03_roi_depth_nguoi.png")


# ---------------------------------------------------------------- Hình 5.4 -> mục 5.2.3
def fig_stgcnn_io():
    """Hình 5.4 (mục 5.2.3): Sơ đồ đầu vào/đầu ra Social-STGCNN và lưới chi phí theo thời gian."""
    fig, ax = canvas(11.5, 3.2, 11.5, 3.2)
    h = box(ax, 0.1, 1.0, 2.0, 1.3, "Lịch sử N người\nN × 8 × 2 (m, odom)\nnội suy 10 Hz, 0,7 s")
    g = box(ax, 2.6, 1.0, 2.2, 1.3, "Dựng đồ thị\nV: vận tốc (dm/bước)\nA: 1/‖vᵢ−vⱼ‖ + I\nLaplace chuẩn hóa")
    m = box(ax, 5.3, 1.0, 2.0, 1.3, "Social-STGCNN\n(ST-GCNN + TXP-CNN)\nra: 1×5×12×N\n(μx, μy, σx, σy, ρ)")
    p = box(ax, 7.8, 1.0, 1.7, 1.3, "Lấy μ, cộng dồn\n/10 → 12 vị trí\n+0,1 … +1,2 s")
    r = box(ax, 10.0, 1.0, 1.4, 1.3, "TimedGrid\n13 × 120 × 120\nGauss σ=0,45 m", "nav")
    for u, v in ((h, g), (g, m), (m, p), (p, r)):
        arrow(ax, u, v)
    ax.text(0.1, 0.45, "Track đứng yên (biên độ < 8 cm) giữ nguyên vị trí hiện tại; track mới chưa đủ 0,7 s "
                       "được tô ở vị trí hiện tại cho cả 13 lớp.", fontsize=8, color=INK2)
    save(fig, "H5_04_stgcnn_vao_ra.png")


# ---------------------------------------------------------------- Hình 5.5 -> mục 5.2.3
def _cv_predict(histories):
    v = histories[:, -1] - histories[:, -2]
    return histories[:, -1:] + v[:, None] * np.arange(1, 13)[None, :, None]


def fig_forecast_grid():
    """Hình 5.5 (mục 5.2.3/5.2.5): Dự báo 2 người cắt ngang và lát chi phí social tại +0,6 s."""
    from stgcnn_core import RADIUS, RESOLUTION, SIZE, raster

    t = np.arange(-7, 1) * 0.1
    p1 = np.stack([1.4 + 0 * t, -0.9 + 1.1 * (t + 0.7)], 1)       # đi ngang trước robot
    p2 = np.stack([2.4 - 0.8 * (t + 0.7), 0.6 + 0.15 * (t + 0.7)], 1)  # đi ngược chiều
    hist = np.stack([p1, p2]).astype(np.float32)
    label = "Social-STGCNN Full52 (ONNX, CPU)"
    try:
        from stgcnn_core import Predictor
        fut = Predictor(SOCIAL / "model/stgcnn.onnx", backend="cpu")(hist)
    except Exception as exc:  # noqa: BLE001
        print("  (không chạy được model thật:", exc, "– dùng vận tốc không đổi)")
        fut = _cv_predict(hist)
        label = "MINH HỌA: vận tốc không đổi (chưa có onnxruntime)"
    paths = [np.vstack([h[-1], f]) for h, f in zip(hist, fut)]
    origin, costs, occ = raster(np.array([0.0, 0.0]), paths)
    fig, ax = plt.subplots(figsize=(6.8, 5.6))
    ext = [origin[0], origin[0] + SIZE * RESOLUTION, origin[1], origin[1] + SIZE * RESOLUTION]
    im = ax.imshow(costs[6], origin="lower", extent=ext, cmap="Oranges", vmin=0, vmax=100)
    cb = fig.colorbar(im, ax=ax, shrink=0.8)
    cb.set_label("Chi phí social lát +0,6 s (0–100)")
    for i, (h, f) in enumerate(zip(hist, fut)):
        ax.plot(h[:, 0], h[:, 1], "-o", color=INK2, ms=3, lw=1.5, label="Lịch sử 0,7 s" if i == 0 else None)
        ax.plot(np.r_[h[-1, 0], f[:, 0]], np.r_[h[-1, 1], f[:, 1]], "-", color=C1, lw=2,
                label="Dự báo +0,1…+1,2 s" if i == 0 else None)
        ax.plot(f[:, 0], f[:, 1], "o", color=C1, ms=3.5)
        ax.add_patch(plt.Circle(h[-1], RADIUS, fill=False, ec=C3, lw=1.5))
        ax.text(h[-1, 0] + 0.1, h[-1, 1] - 0.25, f"ID {i + 1}", fontsize=8.5, color=INK)
    ax.add_patch(Rectangle((-0.1275, -0.11), 0.255, 0.22, fc="#ffffff", ec=INK, lw=1.2))
    ax.annotate("", (0.35, 0), (0.0, 0), arrowprops=dict(arrowstyle="-|>", color=INK))
    ax.text(-0.15, -0.35, "robot\n(base_footprint)", fontsize=8, color=INK)
    ax.plot([], [], "o", mfc="none", mec=C3, label=f"Bán kính chiếm chỗ {RADIUS:.2f} m".replace(".", ","))
    vn(ax)
    ax.set_xlim(-0.6, 3.0)
    ax.set_ylim(-1.4, 1.6)
    ax.set_aspect("equal")
    ax.set_xlabel("x odom (m)")
    ax.set_ylabel("y odom (m)")
    ax.grid(color=GRID, lw=0.5)
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    ax.set_title(f"Kịch bản tổng hợp 2 người – {label}", fontsize=9.5, color=INK, loc="left")
    save(fig, "H5_05_du_bao_va_luoi_chi_phi.png")


# ---------------------------------------------------------------- Hình 5.6 -> mục 5.2.4
def fig_social_cost_profile():
    """Hình 5.6 (mục 5.2.4): Hàm chi phí theo khoảng cách và cửa sổ thời gian áp dụng trong MPPI."""
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 3.8))
    d = np.linspace(0, 1.8, 300)
    a.plot(d, 100 * np.exp(-d ** 2 / (2 * 0.45 ** 2)), color=C1, lw=2)
    a.axvline(0.30, color=C2, ls="--", lw=1.2)
    a.text(0.33, 92, "bán kính chiếm chỗ 0,30 m\n(mặt nạ /social/occupancy)", fontsize=8, color=INK)
    a.text(0.75, 40, "c = 100·exp(−d²/2σ²), σ = 0,45 m", fontsize=8.5, color=INK)
    a.set_xlabel("Khoảng cách tới tâm người dự báo d (m)")
    a.set_ylabel("Giá trị ô lưới (0–100)")
    a.grid(color=GRID, lw=0.5)
    a.set_title("a) Hồ sơ chi phí của một lát thời gian", fontsize=10, color=INK, loc="left")
    dt, steps = 0.05, 35
    for k, age in enumerate((0.05, 0.15, 0.25)):
        used = sum(1 for s in range(steps) if age + (s + 1) * dt <= 1.200001)
        b.barh(k, used * dt, left=0, color=C1, height=0.55)
        b.barh(k, (steps - used) * dt, left=used * dt, color=GRID, height=0.55)
        b.text(used * dt / 2, k, f"{used} bước có chi phí social", ha="center", va="center",
               color="#ffffff", fontsize=8)
    b.set_yticks(range(3), ["tuổi lưới 50 ms", "150 ms", "250 ms (giới hạn)"])
    b.set_xlabel("Thời gian trong rollout MPPI (s); 35 bước × 0,05 s")
    b.set_xlim(0, 1.75)
    b.set_title("b) Phần rollout chịu chi phí social (≤ 1,2 s tính từ ảnh)", fontsize=10, color=INK, loc="left")
    b.text(1.35, 2, "chỉ critic nền", fontsize=8, color=INK, ha="center", va="center")
    vn(a)
    b.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:g}".replace(".", ",")))
    save(fig, "H5_06_ham_chi_phi_social_mppi.png")


# ---------------------------------------------------------------- Hình 5.7 -> mục 5.2.5
def fig_command_chain():
    """Hình 5.7 (mục 5.2.5): Chuỗi lệnh vận tốc và các lớp chặn an toàn."""
    fig, ax = canvas(12, 2.6, 12, 2.6)
    names = [("MPPI\nFollowPath", "nav"), ("velocity\nsmoother", "nav"), ("cmd_mux\n(nav/teleop)", "safe"),
             ("CommandOwner\n(lease)", "safe"), ("Traversability\nsafety (mặt sàn)", "safe"),
             ("Collision Monitor\nLiDAR + depth", "safe"), ("ESP32\nfirmware", "sensor")]
    prev = None
    for i, (n, k) in enumerate(names):
        cur = box(ax, 0.1 + i * 1.7, 1.0, 1.45, 1.1, n, k, size=8.5)
        if prev:
            arrow(ax, prev, cur)
        prev = cur
    ax.text(0.1, 0.45, "Thiếu camera / LiDAR / bằng chứng mặt sàn / odometry hợp lệ → chặn lệnh. "
                       "Chi phí social chỉ ảnh hưởng chọn quỹ đạo, không thay các lớp chặn.", fontsize=8.5, color=INK2)
    save(fig, "H5_07_chuoi_lenh_an_toan.png")


# ---------------------------------------------------------------- Hình 5.8 -> mục 5.2.6
def fig_room_flow():
    """Hình 5.8 (mục 5.2.6): Luồng đánh dấu phòng – điều hướng – chụp ảnh – OCR trên server."""
    fig, ax = canvas(12, 3.4, 12, 3.4)
    a = box(ax, 0.1, 1.8, 1.9, 1.2, "SLAM + mark_room.py\nlưu x, y, yaw\n<map>_rooms.yaml", "nav")
    b = box(ax, 2.5, 1.8, 1.9, 1.2, "navigate_to_room.py\n/ RViz marker\n→ NavigateToPose", "nav")
    c = box(ax, 4.9, 1.8, 1.9, 1.2, "goal_snapshot_node\nchờ SUCCEEDED\n+ settle 1 s", "safe")
    d = box(ax, 7.3, 1.8, 1.9, 1.2, "Webcam USB riêng\nJPEG 640×480\nq = 92", "sensor")
    e = box(ax, 9.7, 1.8, 2.2, 1.2, "Server Website\nPOST multipart (token)\nDBNet → TrOCR", "ai")
    for u, v in ((a, b), (b, c), (c, d), (d, e)):
        arrow(ax, u, v)
    f = box(ax, 7.3, 0.2, 4.6, 1.0, "metadata gửi kèm expected_room (phòng gần nhất ≤ 1 m\n"
                                    "theo pose map khi chụp) để đối chiếu với chuỗi OCR", "ai")
    arrow(ax, e, f, side="d")
    ax.text(0.1, 0.55, "Outbox pending/ → gửi lại tối đa 3 lần;\nIdempotency-Key = capture_id; 409 = đã nhận.",
            fontsize=8, color=INK2)
    save(fig, "H5_08_luong_nhan_dien_phong.png")


# ---------------------------------------------------------------- Hình 5.9 -> mục 5.3.1
def fig_tf_tree():
    """Hình 5.9 (mục 5.3.1): Cây TF và nguồn phát của từng phép biến đổi."""
    fig, ax = canvas(10, 5.2, 10, 5.2)
    m = box(ax, 4.0, 4.3, 2.0, 0.6, "map", "nav")
    o = box(ax, 4.0, 3.2, 2.0, 0.6, "odom", "nav")
    bf = box(ax, 4.0, 2.1, 2.0, 0.6, "base_footprint", "nav")
    bl = box(ax, 4.0, 1.25, 2.0, 0.5, "base_link", "nav")
    for u, v in ((m, o), (o, bf), (bf, bl)):
        arrow(ax, u, v, side="d")
    ax.text(6.2, 3.95, "AMCL (navigation) / slam_toolbox (mapping)", fontsize=8.5, color=INK2)
    ax.text(6.2, 2.8, "robot_localization EKF 30 Hz\n(vx, vy từ /wheel/odom; ωz từ odom + IMU)",
            fontsize=8.5, color=INK2)
    ax.text(6.2, 1.85, "robot_state_publisher (URDF, dimensions.yaml)", fontsize=8.5, color=INK2)
    kids = ["laser_frame\nx=0,060 z=0,240\nyaw=π", "camera_link\nx=0,075 z=0,210\n→ *_optical_frame",
            "imu_link\nx=0,005 z=0,060", "4 khớp bánh\nmecanum\nr = 0,031 m"]
    for i, text in enumerate(kids):
        k = box(ax, 0.6 + i * 2.3, 0.0, 1.9, 0.85, text, "sensor", size=7.5)
        ax.add_patch(FancyArrowPatch((5.0, 1.25), (k[0] + k[2] / 2, 0.85), arrowstyle="-|>",
                                     mutation_scale=9, color=INK2, lw=0.8))
    save(fig, "H5_09_cay_tf.png")


# ---------------------------------------------------------------- Hình 5.10 -> mục 5.3.3
def fig_latency():
    """Hình 5.10 (mục 5.3.3): CPU time trước/sau khi chuyển sang TensorRT GPU (số liệu docs/E09_DEPTH_STGCNN.md)."""
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 3.9))
    stages = ["Tiền xử lý RGB +\nYOLO + giải mã", "Dựng lưới\n1 track", "Dựng lưới\n4 track", "Dựng lưới\n12 track"]
    before = [5.40, 2.31, 3.15, 5.29]
    after = [0.48, 0.18, 0.18, 0.23]  # YOLO: lấy cận trên của khoảng 0,41–0,48 ms
    x = np.arange(len(stages))
    w = 0.36
    a.bar(x - w / 2 - 0.01, before, w, color=C2, label="Trước (CPU)")
    a.bar(x + w / 2 + 0.01, after, w, color=C1, label="Sau (CUDA/TensorRT)")
    for i in x:
        a.text(i - w / 2, before[i] + 0.1, f"{before[i]:.2f}".replace(".", ","), ha="center", fontsize=8, color=INK)
        a.text(i + w / 2, after[i] + 0.1, f"{after[i]:.2f}".replace(".", ","), ha="center", fontsize=8, color=INK)
    a.set_xticks(x, stages, fontsize=8.5)
    a.set_ylabel("CPU time mỗi lượt (ms)")
    a.legend(frameon=False, fontsize=8.5)
    a.grid(axis="y", color=GRID, lw=0.5)
    a.set_axisbelow(True)
    a.set_title("a) Công đoạn trên Orin Nano (120 lượt / 100 lượt)", fontsize=10, color=INK, loc="left")
    tracks = [1, 4, 12]
    onnx = [0.300, 0.342, 0.442]
    trt = [0.248, 0.268, 0.316]
    xi = np.arange(3)
    b.bar(xi - w / 2 - 0.01, onnx, w, color=C2, label="ONNX Runtime CPU")
    b.bar(xi + w / 2 + 0.01, trt, w, color=C1, label="TensorRT GPU FP32")
    for i in xi:
        b.text(i - w / 2, onnx[i] + 0.006, f"{onnx[i]:.3f}".replace(".", ","), ha="center", fontsize=8, color=INK)
        b.text(i + w / 2, trt[i] + 0.006, f"{trt[i]:.3f}".replace(".", ","), ha="center", fontsize=8, color=INK)
    b.set_xticks(xi, [f"{n} track" for n in tracks])
    b.set_ylabel("CPU time mỗi suy luận (ms)")
    b.legend(frameon=False, fontsize=8.5, loc="upper left")
    b.grid(axis="y", color=GRID, lw=0.5)
    b.set_axisbelow(True)
    b.set_ylim(0, 0.52)
    vn(a, b, x=False)
    b.set_title("b) Social-STGCNN, sm87, TensorRT 10.16 (19/12/2026)", fontsize=10, color=INK, loc="left")
    save(fig, "H5_10_do_tre_jetson.png")


# ---------------------------------------------------------------- Hình 5.1 -> mục 5.1.1 / 5.3.1
def fig_map(map_yaml, keepout_yaml=None, rooms_yaml=None):
    """Hình 5.1 (mục 5.1.1 và 5.3.1): Bản đồ thực nghiệm + vùng keepout + điểm phòng."""
    import yaml
    from matplotlib.image import imread

    def load(path):
        meta = yaml.safe_load(Path(path).read_text())
        img = imread(str((Path(path).parent / meta["image"]).resolve()))
        if img.ndim == 3:
            img = img[..., 0]
        h, w = img.shape
        r, (ox, oy, _) = meta["resolution"], meta["origin"]
        return img, [ox, ox + w * r, oy, oy + h * r], meta

    img, ext, meta = load(map_yaml)
    fig, ax = plt.subplots(figsize=(11, 6))
    ax.imshow(img, cmap="gray", extent=ext, origin="upper", interpolation="nearest")
    if keepout_yaml:
        k, kext, _ = load(keepout_yaml)
        blocked = np.ma.masked_where(k > (k.max() / 2), np.ones_like(k, dtype=float))
        ax.imshow(blocked, cmap=matplotlib.colors.ListedColormap([C2]), alpha=0.35, extent=kext, origin="upper")
        ax.plot([], [], "s", color=C2, alpha=0.5, label="Vùng keepout")
    if rooms_yaml:
        rooms = yaml.safe_load(Path(rooms_yaml).read_text())["rooms"]
        for name, p in rooms.items():
            ax.plot(p["x"], p["y"], "o", color=C1, ms=6)
            ax.annotate("", (p["x"] + 0.5 * np.cos(p["yaw"]), p["y"] + 0.5 * np.sin(p["yaw"])),
                        (p["x"], p["y"]), arrowprops=dict(arrowstyle="-|>", color=C1))
            ax.text(p["x"] + 0.15, p["y"] + 0.15, name, fontsize=8, color=INK)
        ax.plot([], [], "o", color=C1, label="Điểm phòng (x, y, yaw)")
    ax.set_xlabel("x map (m)")
    ax.set_ylabel("y map (m)")
    ax.set_title(f"{Path(map_yaml).stem} – {meta['resolution']:.3f} m/pixel".replace(".", ","), fontsize=10, color=INK, loc="left")
    if keepout_yaml or rooms_yaml:
        ax.legend(frameon=True, facecolor=SURF, edgecolor=GRID, fontsize=8.5, loc="best")
    save(fig, f"H5_01_ban_do_{Path(map_yaml).stem}.png")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map")
    ap.add_argument("--keepout")
    ap.add_argument("--rooms")
    args = ap.parse_args()
    for f in (fig_pipeline, fig_depth_roi, fig_stgcnn_io, fig_forecast_grid, fig_social_cost_profile,
              fig_command_chain, fig_room_flow, fig_tf_tree, fig_latency):
        f()
    if args.map:
        fig_map(args.map, args.keepout, args.rooms)


if __name__ == "__main__":
    main()
