#!/usr/bin/env python3
"""Sinh hình cho Chương 2 (cơ sở lý thuyết). Dùng chung kiểu vẽ với script Chương 5.

Chạy từ gốc repo:  python3 docs/report_ch2/make_figures_ch2.py
Ảnh PNG lưu ở docs/report_ch2/figures/.
"""

import sys
from pathlib import Path

import numpy as np
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "report_ch5"))
import make_figures_ch5 as base  # noqa: E402

base.OUT = HERE / "figures"
plt, box, arrow, canvas, save = base.plt, base.box, base.arrow, base.canvas, base.save
C1, C2, C3, INK, INK2, GRID = base.C1, base.C2, base.C3, base.INK, base.INK2, base.GRID


def fig_nav2():
    """Hình 2.2 (cuối mục 2.3.3): Kiến trúc tổng quát của Nav2."""
    fig, ax = canvas(11, 4.6, 11, 4.6)
    goal = box(ax, 0.1, 3.3, 1.8, 0.9, "Đích\n(NavigateToPose)", "safe")
    bt = box(ax, 2.4, 3.3, 2.2, 0.9, "BT Navigator\n(cây hành vi)", "nav")
    pl = box(ax, 5.2, 3.3, 2.3, 0.9, "Planner server\nđường toàn cục (A*)", "nav")
    ct = box(ax, 8.1, 3.3, 2.8, 0.9, "Controller server\nDWB / MPPI → cmd_vel", "nav")
    bh = box(ax, 2.4, 1.9, 2.2, 0.9, "Behavior server\nquay, lùi, chờ", "nav")
    gc = box(ax, 5.2, 1.9, 2.3, 0.9, "Costmap toàn cục", "nav")
    lc = box(ax, 8.1, 1.9, 2.8, 0.9, "Costmap cục bộ\n(cửa sổ lăn quanh robot)", "nav")
    layers = box(ax, 5.2, 0.3, 5.7, 1.0, "Các lớp costmap: tĩnh (bản đồ) · vật cản (LiDAR) · voxel (depth) ·\n"
                                         "lạm phát (inflation) · vùng cấm (keepout)", "sensor", size=8.5)
    loc = box(ax, 0.1, 0.3, 4.5, 1.0, "Định vị: map → odom (AMCL)\nodom → base_link (odometry / EKF)", "sensor", size=8.5)
    arrow(ax, goal, bt)
    arrow(ax, bt, pl)
    arrow(ax, pl, ct, "path")
    arrow(ax, bt, bh, side="d")
    arrow(ax, gc, pl, side="u")
    arrow(ax, lc, ct, side="u")
    arrow(ax, layers, gc, side="u")
    ax.add_patch(FancyArrowPatch((9.5, 1.3), (9.5, 1.9), arrowstyle="-|>", mutation_scale=11, color=INK2))
    save(fig, "H2_02_kien_truc_nav2.png")


def _smoothstep(x, a, b):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def _scene(ax, predictive):
    """Người đi ngược chiều robot trong hành lang hẹp."""
    ax.add_patch(Rectangle((-0.5, -1.25), 7.0, 0.1, color=INK2))
    ax.add_patch(Rectangle((-0.5, 1.15), 7.0, 0.1, color=INK2))
    ax.add_patch(Rectangle((-0.15, -0.12), 0.3, 0.24, fc="white", ec=INK, lw=1.2))
    ax.text(-0.3, -0.45, "robot", fontsize=8, color=INK)
    ax.plot(6.0, 0, "*", color=INK, ms=10)
    ax.text(5.85, -0.35, "đích", fontsize=8, color=INK)
    p0 = np.array([4.6, 0.0])
    ax.add_patch(Circle(p0, 0.18, color=C2))
    ax.text(p0[0] - 0.2, p0[1] - 0.5, "người (hiện tại)", fontsize=8, color=INK)
    x = np.linspace(0, 6, 200)
    if predictive:
        fut = p0 - np.c_[np.linspace(0.1, 1.2, 12), np.zeros(12)] * 1.0
        ax.plot(fut[:, 0], fut[:, 1], "-o", color=C2, ms=3, lw=1.5)
        for k in (5, 11):
            ax.add_patch(Circle(fut[k], 0.3, fill=False, ec=C2, ls="--", lw=1))
        ax.text(3.0, -0.75, "vị trí dự báo +0,6 s / +1,2 s", fontsize=8, color=INK)
        y = 0.7 * _smoothstep(x, 0.6, 2.0) * (1 - _smoothstep(x, 4.9, 5.9))
        ax.plot(x, y, color=C1, lw=2.2)
        ax.text(0.7, 0.8, "đổi làn sớm, giữ khoảng cách", fontsize=8, color=INK)
        ax.set_title("b) Tránh dựa trên dự báo: phạt nơi người sắp tới", fontsize=10, color=INK, loc="left")
    else:
        ax.annotate("", p0 - np.array([0.6, 0]), p0, arrowprops=dict(arrowstyle="-|>", color=C2))
        y = 0.6 * _smoothstep(x, 3.2, 3.6) * (1 - _smoothstep(x, 5.0, 5.9))
        ax.plot(x, y, color=C1, lw=2.2)
        ax.plot(3.35, 0.05, "x", color=INK, ms=9, mew=2)
        ax.text(1.4, -0.45, "gặp sát mới né → phanh gấp, đổi hướng đột ngột", fontsize=8, color=INK)
        ax.set_title("a) Tránh phản ứng: chỉ biết vị trí hiện tại", fontsize=10, color=INK, loc="left")
    ax.set_xlim(-0.6, 6.6)
    ax.set_ylim(-1.4, 1.4)
    ax.set_aspect("equal")
    ax.axis("off")


def fig_reactive_vs_predictive():
    """Hình 2.3 (cuối mục 2.3.4): So sánh tránh phản ứng và tránh dựa trên dự báo (sơ đồ khái niệm)."""
    fig, (a, b) = plt.subplots(2, 1, figsize=(8.5, 5.8))
    _scene(a, predictive=False)
    _scene(b, predictive=True)
    fig.text(0.01, 0.01, "Sơ đồ khái niệm, không phải dữ liệu đo.", fontsize=7.5, color=INK2)
    save(fig, "H2_03_phan_ung_vs_du_bao.png")


def fig_ocr():
    """Hình 2.4 (cuối mục 2.4.5): OCR hai giai đoạn và xác minh đích."""
    fig, ax = canvas(11.5, 3.4, 11.5, 3.4)
    img = box(ax, 0.1, 1.9, 1.8, 1.1, "Ảnh biển phòng\n(camera)", "sensor")
    det = box(ax, 2.4, 1.9, 2.3, 1.1, "Phát hiện vùng chữ\nDBNet\n(bản đồ xác suất)", "ai")
    rec = box(ax, 5.2, 1.9, 2.3, 1.1, "Nhận dạng chuỗi\nTrOCR (ViT encoder\n+ text decoder)", "ai")
    norm = box(ax, 8.0, 1.9, 1.6, 1.1, "Chuẩn hóa\nchuỗi\n\"E2.104\"", "ai")
    ver = box(ax, 10.0, 1.0, 1.4, 2.0, "Xác minh\nđích\n(cả hai\nkhớp)", "safe")
    pose = box(ax, 5.2, 0.3, 4.4, 0.9, "Vị trí robot trên bản đồ ↔ tọa độ phòng đã đánh dấu", "nav")
    for u, v in ((img, det), (det, rec), (rec, norm)):
        arrow(ax, u, v)
    ax.add_patch(FancyArrowPatch((9.6, 2.45), (10.0, 2.45), arrowstyle="-|>", mutation_scale=11, color=INK2))
    ax.add_patch(FancyArrowPatch((9.6, 0.75), (10.0, 1.3), arrowstyle="-|>", mutation_scale=11, color=INK2))
    save(fig, "H2_04_ocr_hai_giai_doan.png")


if __name__ == "__main__":
    fig_nav2()
    fig_reactive_vs_predictive()
    fig_ocr()
