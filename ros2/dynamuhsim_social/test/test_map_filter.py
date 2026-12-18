# Ported from AI4Robotics@62cee62:ros/social_nav/test/test_map_filter.py
"""Unit test và test node ROS cho Thay đổi 3: lọc mode dự báo theo bản đồ tĩnh hoặc local costmap."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dynamuhsim_social.map_filter import GridMap, clip_mode_to_grid, filter_modes_with_grid


# ------------------------------------------------------------------ GridMap: OccupancyGrid & Costmap
def test_occupancy_grid_thresholds_unknown_and_bounds():
    data = np.array([
        [-1, 0, 64, 65, 100],
        [0, 50, 65, 99, -1],
    ], dtype=np.int8)
    grid = GridMap.from_occupancy_grid(
        data.ravel(), width=5, height=2, resolution=1.0, origin_x=0.0, origin_y=0.0, occupied_threshold=65,
    )
    pts = np.array([
        [0.5, 0.5],   # -1 unknown -> False
        [1.5, 0.5],   # 0 free -> False
        [2.5, 0.5],   # 64 < 65 -> False
        [3.5, 0.5],   # 65 >= 65 -> True
        [4.5, 0.5],   # 100 >= 65 -> True
        [4.5, 1.5],   # -1 unknown -> False
        [-0.5, 0.5],  # ngoài biên -> False
        [5.5, 0.5],   # ngoài biên -> False
        [np.nan, 0.5],  # NaN -> False
    ])
    assert grid.is_occupied(pts).tolist() == [False, False, False, True, True, False, False, False, False]


def test_costmap_lethal_only_ignores_inflated_inscribed_and_unknown():
    # 0=FREE, 128=inflated, 253=INSCRIBED, 254=LETHAL, 255=NO_INFORMATION (unknown!)
    data = np.array([[0, 128, 253, 254, 255]], dtype=np.uint8)
    grid = GridMap.from_costmap(
        data.ravel(), size_x=5, size_y=1, resolution=1.0, origin_x=0.0, origin_y=0.0, lethal_threshold=254,
    )
    pts = np.array([[0.5, 0.5], [1.5, 0.5], [2.5, 0.5], [3.5, 0.5], [4.5, 0.5], [9.5, 0.5]])
    assert grid.is_occupied(pts).tolist() == [False, False, False, True, False, False]


def test_costmap_patch_update():
    data = np.zeros((10, 10), dtype=np.uint8)
    grid = GridMap.from_costmap(data.ravel(), size_x=10, size_y=10, resolution=0.5, origin_x=0.0, origin_y=0.0)
    assert not grid.is_occupied(np.array([[1.25, 1.25]]))[0]

    patch = np.full((2, 2), 254, dtype=np.uint8)
    assert grid.apply_patch(2, 2, 2, 2, patch.ravel()) is True
    assert grid.is_occupied(np.array([[1.25, 1.25]]))[0] is np.True_
    assert grid.is_occupied(np.array([[0.25, 0.25]]))[0] is np.False_

    # Patch sai kích thước hoặc tràn biên phải bị từ chối an toàn.
    assert grid.apply_patch(9, 9, 2, 2, patch.ravel()) is False
    assert grid.apply_patch(0, 0, 2, 2, np.zeros(3, dtype=np.uint8)) is False


# ------------------------------------------------------------------ Lọc & cắt mode
def _vertical_wall_grid(wall_x0=1.0, wall_x1=1.2, res=0.05, is_costmap=False):
    # Lưới x in [-2, 6], y in [-4, 4] -> 160 x 160 ô.
    w, h = 160, 160
    ox, oy = -2.0, -4.0
    ix0 = int(round((wall_x0 - ox) / res))
    ix1 = int(round((wall_x1 - ox) / res))
    if is_costmap:
        arr = np.zeros((h, w), dtype=np.uint8)
        arr[:, ix0:ix1] = 254
        return GridMap.from_costmap(arr.ravel(), w, h, res, ox, oy, frame_id="odom")
    arr = np.zeros((h, w), dtype=np.int8)
    arr[:, ix0:ix1] = 100
    return GridMap.from_occupancy_grid(arr.ravel(), w, h, res, ox, oy, frame_id="map")


def test_static_map_clips_wall_mode_and_reweights():
    grid = _vertical_wall_grid(wall_x0=1.0, wall_x1=1.2, res=0.05, is_costmap=False)
    cur = np.array([0.0, 0.0])
    # Mode 0 (trọng số 0.6): đi thẳng xuyên tường x = 0.4, 0.8, 1.2, 1.6, 2.0, 2.4
    m_wall = np.stack([0.4 * np.arange(1, 7), np.zeros(6)], -1)
    # Mode 1 (trọng số 0.4): rẽ trái theo +y, hoàn toàn tự do
    m_free = np.stack([np.zeros(6), 0.4 * np.arange(1, 7)], -1)

    res = filter_modes_with_grid(
        cur, np.stack([m_wall, m_free]), np.array([0.6, 0.4]), grid,
        step_m=0.05, hit_weight_scale=0.2, keep_if_all_hit=True,
    )
    assert res.n_clipped == 1
    assert res.all_hit_kept is False
    # Tổng trọng số = 1; mode tự do được đẩy lên đầu (0.4 / 0.52), mode chạm tường xuống sau (0.12 / 0.52).
    assert np.isclose(res.weights.sum(), 1.0)
    assert np.allclose(res.weights, [0.4 / 0.52, 0.12 / 0.52])
    assert res.hit_mask.tolist() == [False, True]
    # Mode tự do giữ nguyên.
    assert np.allclose(res.modes[0], m_free)
    # Mode chạm tường: 2 bước đầu (0.4, 0.8) giữ nguyên; từ bước 3 trở đi dừng ngay trước tường x < 1.0!
    clipped = res.modes[1]
    assert np.allclose(clipped[:2], m_wall[:2])
    assert np.all(clipped[2:, 0] < 1.0) and np.all(clipped[2:, 0] >= 0.95)
    assert np.allclose(clipped[2:], clipped[2][None, :])  # các điểm sau đứng yên tại điểm dừng
    assert not grid.is_occupied(clipped).any()


def test_all_modes_hit_kept_unchanged_rule3():
    grid = _vertical_wall_grid(wall_x0=1.0, wall_x1=1.2, res=0.05, is_costmap=False)
    cur = np.array([0.0, 0.0])
    m0 = np.stack([0.4 * np.arange(1, 7), np.zeros(6)], -1)
    m1 = np.stack([0.4 * np.arange(1, 7), 0.1 * np.arange(1, 7)], -1)
    modes = np.stack([m0, m1])
    w = np.array([0.7, 0.3])

    res = filter_modes_with_grid(cur, modes, w, grid, keep_if_all_hit=True)
    assert res.all_hit_kept is True
    assert res.n_clipped == 0
    assert np.allclose(res.modes, modes)
    assert np.allclose(res.weights, w)

    # Khi tắt keep_if_all_hit -> cắt cả hai mode.
    res_clip = filter_modes_with_grid(cur, modes, w, grid, keep_if_all_hit=False)
    assert res_clip.all_hit_kept is False
    assert res_clip.n_clipped == 2
    assert np.all(res_clip.modes[:, :, 0] < 1.0)


def test_thin_wall_between_waypoints_caught_by_dense_interpolation():
    # Tường mỏng 1 ô (5 cm) tại x in [0.20, 0.25], nằm lọt giữa x_0 = 0.0 và x_1 = 0.5!
    grid = _vertical_wall_grid(wall_x0=0.20, wall_x1=0.25, res=0.05, is_costmap=False)
    cur = np.array([0.0, 0.0])
    mode = np.stack([0.5 * np.arange(1, 6), np.zeros(5)], -1)  # 0.5, 1.0, 1.5, 2.0, 2.5 (đều không chạm tường)
    assert not grid.is_occupied(mode).any()

    clipped, hit = clip_mode_to_grid(cur, mode, grid, step_m=0.05)
    assert hit is True
    assert np.all(clipped[:, 0] < 0.20)
    assert np.all(clipped[:, 0] >= 0.15)


def test_noisy_current_position_in_wall_does_not_penalize_escaping_mode():
    # Người đứng sát tường nên x_0 hơi lấn vào ô tường [1.0, 1.2], nhưng mode 0 đi ra vùng trống (-x)
    # còn mode 1 đi xuyên sâu vào tường (+x).
    grid = _vertical_wall_grid(wall_x0=1.0, wall_x1=1.2, res=0.05, is_costmap=False)
    cur = np.array([1.01, 0.0])
    m_escape = np.stack([1.01 - 0.4 * np.arange(1, 5), np.zeros(4)], -1)
    m_into = np.stack([1.01 + 0.4 * np.arange(1, 5), np.zeros(4)], -1)

    res = filter_modes_with_grid(cur, np.stack([m_into, m_escape]), np.array([0.5, 0.5]), grid)
    assert res.all_hit_kept is False
    assert res.n_clipped == 1
    assert np.allclose(res.modes[0], m_escape)
    assert res.weights[0] > res.weights[1]


def test_unknown_cells_and_out_of_bounds_in_local_costmap_are_not_obstacles():
    # Local costmap rolling 4x4 m quanh gốc (x, y in [-2, 2]):
    # nửa trên y > 0 toàn NO_INFORMATION (255); một cột vật cản LETHAL (254) ở x in [0.8, 1.0], y in [-1, 0].
    w, h, res = 80, 80, 0.05
    arr = np.zeros((h, w), dtype=np.uint8)
    arr[40:, :] = 255          # y >= 0: chưa biết (unknown)
    arr[20:40, 56:60] = 254    # x in [0.8, 1.0], y in [-1.0, 0.0]: LETHAL
    grid = GridMap.from_costmap(arr.ravel(), w, h, res, -2.0, -2.0, frame_id="odom")

    cur = np.array([0.0, -0.5])
    # Mode 0 đi vào vùng unknown (255) rồi đi ra ngoài biên costmap (y = 3.5) -> KHÔNG được cắt!
    m_unknown = np.stack([np.zeros(8), -0.5 + 0.5 * np.arange(1, 9)], -1)
    # Mode 1 đi sang phải đập tường LETHAL tại x = 0.8 -> PHẢI bị cắt!
    m_lethal = np.stack([0.4 * np.arange(1, 9), np.full(8, -0.5)], -1)

    res = filter_modes_with_grid(cur, np.stack([m_lethal, m_unknown]), np.array([0.5, 0.5]), grid)
    assert res.n_clipped == 1
    assert res.all_hit_kept is False
    assert np.allclose(res.modes[0], m_unknown)
    # Dừng ngay mép trước vật cản x <= 0.8 (không đi xuyên vào ô LETHAL [0.8, 1.0], thay vì đi tới 3.2 m).
    assert np.all(res.modes[1][:, 0] <= 0.8 + 1e-9)
    assert not grid.is_occupied(res.modes[1]).any()


def test_rotated_map_origin_and_odom_to_map_tf():
    # Map quay 90 độ ở origin (origin_yaw = pi/2), đồng thời frame map dịch (10, 5) và quay +90 độ so với odom:
    # Ta đặt tường ở x_odom = 1.0 bằng cách xây map có origin_yaw = 0, TF map<-odom là t=(10, 5), yaw=pi/2:
    # Khi đó p_map = (10 - y_odom, 5 + x_odom). Tường ở y_map in [6.0, 6.2] tương ứng x_odom in [1.0, 1.2]!
    w, h, res = 100, 100, 0.05
    ox, oy = 8.0, 4.0  # x_map in [8, 13], y_map in [4, 9]
    arr = np.zeros((h, w), dtype=np.int8)
    iy0 = int(round((6.0 - oy) / res))
    iy1 = int(round((6.2 - oy) / res))
    arr[iy0:iy1, :] = 100
    grid = GridMap.from_occupancy_grid(arr.ravel(), w, h, res, ox, oy, frame_id="map")

    yaw = math.pi / 2.0
    tf_odom_to_map = ((10.0, 5.0, 0.0), (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))

    cur_odom = np.array([0.0, 0.0])
    m_hit = np.stack([0.4 * np.arange(1, 6), np.zeros(5)], -1)  # xuyên x_odom = 1.0
    m_free = np.stack([np.zeros(5), 0.4 * np.arange(1, 6)], -1)

    res = filter_modes_with_grid(
        cur_odom, np.stack([m_hit, m_free]), np.array([0.6, 0.4]), grid,
        tf_to_grid=tf_odom_to_map,
    )
    assert res.n_clipped == 1
    assert np.allclose(res.modes[0], m_free)
    assert np.all(res.modes[1][2:, 0] < 1.0) and np.all(res.modes[1][2:, 0] >= 0.95)
    assert np.allclose(res.modes[1][:, 1], 0.0, atol=1e-6)

    # Kiểm tra riêng origin_yaw != 0 (lưới tự xoay 90 độ quanh (0, 0)):
    # Ô (gx=20..24, gy=0..100) với res=0.05, origin_yaw=pi/2 nằm tại y_frame in [1.0, 1.2], x_frame in [-5, 0].
    arr_r = np.zeros((100, 100), dtype=np.int8)
    arr_r[:, 20:24] = 100
    grid_rot = GridMap.from_occupancy_grid(
        arr_r.ravel(), 100, 100, 0.05, 0.0, 0.0, origin_yaw=math.pi / 2.0, frame_id="map",
    )
    assert grid_rot.is_occupied(np.array([[-1.0, 1.1]]))[0] is np.True_
    assert grid_rot.is_occupied(np.array([[-1.0, 0.5]]))[0] is np.False_


# ------------------------------------------------------------------ Config & ROS Node integration
