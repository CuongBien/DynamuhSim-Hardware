# Ported from AI4Robotics@62cee62:ros/social_nav/social_nav/map_filter.py
"""Lọc mode dự báo quỹ đạo theo bản đồ tĩnh (OccupancyGrid) hoặc local costmap (nav2_msgs/Costmap).

Thuần numpy (không phụ thuộc ROS) để unit test được. Quy tắc (xem docs/MAP_VA_CAMERA.md, mục 1.3):
  1. Với mỗi mode, nội suy dày (bước <= step_m, mặc định 0.05 m <= 0.1 m) dọc các đoạn
     x_0 -> x_1 -> ... -> x_H trong frame của bản đồ / costmap.
  2. Nếu có điểm rơi vào ô đã biết là vật cản (OccupancyGrid >= 65, hoặc Costmap == 254 LETHAL;
     ô chưa biết -1 / 255 và vùng ngoài bản đồ KHÔNG bị coi là vật cản):
     - cắt mode tại điểm tự do cuối cùng ngay trước vật cản, các bước sau giữ nguyên vị trí đó;
     - nhân trọng số của mode chạm tường với hit_weight_scale (mặc định 0.2), rồi chuẩn hóa tổng = 1.
  3. Nếu MỌI mode của người đó đều chạm tường thì giữ nguyên (phòng bản đồ cũ, vd. cửa vừa mở).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geom import transform_points, yaw_from_quat


@dataclass
class GridMap:
    """Lưới 2D chiếm chỗ (OccupancyGrid hoặc Nav2 Costmap) thuần numpy."""

    data: np.ndarray            # [H, W], hàng là y (row-major theo chuẩn ROS)
    resolution: float           # mét / ô (> 0)
    origin_x: float
    origin_y: float
    origin_yaw: float = 0.0
    frame_id: str = "map"
    occupied_threshold: int = 65
    unknown_value: int | None = -1

    def __post_init__(self):
        self.data = np.asarray(self.data)
        if self.data.ndim != 2 or self.data.shape[0] == 0 or self.data.shape[1] == 0:
            raise ValueError(f"GridMap.data phải có dạng [H, W] khác rỗng, nhận {self.data.shape}")
        self.resolution = float(self.resolution)
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError(f"resolution phải > 0, nhận {self.resolution}")
        self.origin_x = float(self.origin_x)
        self.origin_y = float(self.origin_y)
        self.origin_yaw = float(self.origin_yaw)
        self.occupied_threshold = int(self.occupied_threshold)
        self._cos_y = math.cos(self.origin_yaw)
        self._sin_y = math.sin(self.origin_yaw)

    @property
    def height(self) -> int:
        return int(self.data.shape[0])

    @property
    def width(self) -> int:
        return int(self.data.shape[1])

    @classmethod
    def from_occupancy_grid(
        cls,
        data,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        origin_yaw: float = 0.0,
        frame_id: str = "map",
        occupied_threshold: int = 65,
    ) -> GridMap:
        """Tạo GridMap từ dữ liệu phẳng của nav_msgs/OccupancyGrid (int8: -1 unknown, 0..100)."""
        w, h = int(width), int(height)
        arr = np.asarray(data, dtype=np.int16)
        if w <= 0 or h <= 0 or arr.size != w * h:
            raise ValueError(f"Kích thước OccupancyGrid không khớp: {arr.size} != {w}*{h}")
        return cls(
            data=arr.reshape(h, w).copy(),
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            origin_yaw=origin_yaw,
            frame_id=str(frame_id),
            occupied_threshold=int(occupied_threshold),
            unknown_value=-1,
        )

    @classmethod
    def from_costmap(
        cls,
        data,
        size_x: int,
        size_y: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        origin_yaw: float = 0.0,
        frame_id: str = "odom",
        lethal_threshold: int = 254,
    ) -> GridMap:
        """Tạo GridMap từ dữ liệu phẳng của nav2_msgs/Costmap (uint8: 254 LETHAL, 255 NO_INFORMATION)."""
        w, h = int(size_x), int(size_y)
        arr = np.asarray(data, dtype=np.uint8)
        if w <= 0 or h <= 0 or arr.size != w * h:
            raise ValueError(f"Kích thước Costmap không khớp: {arr.size} != {w}*{h}")
        return cls(
            data=arr.reshape(h, w).copy(),
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            origin_yaw=origin_yaw,
            frame_id=str(frame_id),
            occupied_threshold=int(lethal_threshold),
            unknown_value=255,
        )

    @classmethod
    def from_ros_occupancy_grid(cls, msg, occupied_threshold: int = 65) -> GridMap:
        """Chuyển message ROS nav_msgs/msg/OccupancyGrid -> GridMap."""
        o = msg.info.origin
        yaw = yaw_from_quat(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        return cls.from_occupancy_grid(
            msg.data,
            msg.info.width,
            msg.info.height,
            msg.info.resolution,
            o.position.x,
            o.position.y,
            origin_yaw=yaw,
            frame_id=msg.header.frame_id,
            occupied_threshold=occupied_threshold,
        )

    @classmethod
    def from_ros_costmap(cls, msg, lethal_threshold: int = 254) -> GridMap:
        """Chuyển message ROS nav2_msgs/msg/Costmap -> GridMap."""
        m = msg.metadata
        o = m.origin
        yaw = yaw_from_quat(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        return cls.from_costmap(
            msg.data,
            m.size_x,
            m.size_y,
            m.resolution,
            o.position.x,
            o.position.y,
            origin_yaw=yaw,
            frame_id=msg.header.frame_id,
            lethal_threshold=lethal_threshold,
        )

    def apply_patch(self, x: int, y: int, width: int, height: int, patch_data) -> bool:
        """Cập nhật một vùng chữ nhật từ OccupancyGridUpdate / CostmapUpdate. Trả True nếu hợp lệ."""
        x, y, w, h = int(x), int(y), int(width), int(height)
        if w <= 0 or h <= 0 or x < 0 or y < 0 or x + w > self.width or y + h > self.height:
            return False
        arr = np.asarray(patch_data, dtype=self.data.dtype)
        if arr.size != w * h:
            return False
        self.data[y: y + h, x: x + w] = arr.reshape(h, w)
        return True

    def world_to_grid(self, pts_xy: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Đổi điểm [..., 2] trong frame_id của lưới sang chỉ số ô (gx, gy, in_bounds)."""
        pts = np.asarray(pts_xy, dtype=float)
        dx = pts[..., 0] - self.origin_x
        dy = pts[..., 1] - self.origin_y
        if abs(self.origin_yaw) > 1e-9:
            lx = self._cos_y * dx + self._sin_y * dy
            ly = -self._sin_y * dx + self._cos_y * dy
        else:
            lx, ly = dx, dy
        finite = np.isfinite(lx) & np.isfinite(ly)
        safe_lx = np.where(finite, lx, -1.0)
        safe_ly = np.where(finite, ly, -1.0)
        gx = np.floor(safe_lx / self.resolution).astype(int)
        gy = np.floor(safe_ly / self.resolution).astype(int)
        in_bounds = finite & (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
        return gx, gy, in_bounds

    def is_occupied(self, pts_xy: np.ndarray) -> np.ndarray:
        """True chỉ ở ô nằm trong bản đồ, KHÔNG phải ô chưa biết, và >= occupied_threshold."""
        gx, gy, in_bounds = self.world_to_grid(pts_xy)
        out = np.zeros(in_bounds.shape, dtype=bool)
        if not in_bounds.any():
            return out
        vals = self.data[gy[in_bounds], gx[in_bounds]]
        occ = vals >= self.occupied_threshold
        if self.unknown_value is not None:
            occ = occ & (vals != self.unknown_value)
        out[in_bounds] = occ
        return out


@dataclass
class MapFilterResult:
    """Kết quả lọc các mode dự báo của một người theo bản đồ / costmap."""

    modes: np.ndarray       # [M, H, 2], sắp xếp giảm dần theo trọng số
    weights: np.ndarray     # [M], tổng = 1
    hit_mask: np.ndarray    # [M] bool tương ứng với `modes` đầu ra
    n_clipped: int          # số mode thực sự bị cắt (0 nếu all_hit_kept)
    all_hit_kept: bool      # True nếu mọi mode đều chạm vật cản và được giữ nguyên


def _to_grid_xy(pts_xy: np.ndarray, tf_to_grid) -> np.ndarray:
    if tf_to_grid is None:
        return pts_xy
    tr, q = tf_to_grid
    pts3 = np.zeros((len(pts_xy), 3), dtype=float)
    pts3[:, :2] = pts_xy
    return transform_points(pts3, tr, q)[:, :2]


def clip_mode_to_grid(
    cur_xy,
    mode_xy: np.ndarray,
    grid: GridMap,
    *,
    step_m: float = 0.05,
    tf_to_grid=None,
) -> tuple[np.ndarray, bool]:
    """Kiểm tra một mode [H, 2] dọc từ cur_xy -> x_1 -> ... -> x_H và cắt trước ô vật cản đầu tiên.

    Trả (mode_đã_cắt [H, 2], hit: bool). Nếu cắt tại đoạn k (từ x_k tới x_{k+1}), người dừng ở
    điểm tự do cuối cùng trước tường và mọi bước mode[k:] giữ nguyên tọa độ đó.
    """
    cur = np.asarray(cur_xy, dtype=float).reshape(2)
    clipped = np.asarray(mode_xy, dtype=float).copy()
    if clipped.ndim != 2 or clipped.shape[1] != 2:
        raise ValueError(f"mode_xy phải có dạng [H, 2], nhận {clipped.shape}")
    if len(clipped) == 0:
        return clipped, False

    # Bước nội suy không vượt quá step_m và không vượt quá 0.5 * resolution để không nhảy qua tường mỏng.
    eff_step = min(max(float(step_m), 1e-3), max(0.5 * grid.resolution, 1e-3))

    way_odom = np.vstack([cur[None, :], clipped])     # [H+1, 2]
    way_grid = _to_grid_xy(way_odom, tf_to_grid)      # [H+1, 2]

    for k in range(len(clipped)):
        p0_o, p1_o = way_odom[k], way_odom[k + 1]
        p0_g, p1_g = way_grid[k], way_grid[k + 1]
        seg_len = float(np.linalg.norm(p1_g - p0_g))
        n_sub = max(1, int(math.ceil(seg_len / eff_step)))
        ss = np.linspace(1.0 / n_sub, 1.0, n_sub)
        pts_g = p0_g[None, :] + ss[:, None] * (p1_g - p0_g)[None, :]
        occ = grid.is_occupied(pts_g)
        if occ.any():
            first_hit = int(np.argmax(occ))
            if first_hit == 0:
                stop_o = p0_o
            else:
                s_free = float(ss[first_hit - 1])
                stop_o = p0_o + s_free * (p1_o - p0_o)
            clipped[k:] = stop_o
            return clipped, True
    return clipped, False


def filter_modes_with_grid(
    cur_xy,
    modes: np.ndarray,
    weights: np.ndarray,
    grid: GridMap | None,
    *,
    step_m: float = 0.05,
    hit_weight_scale: float = 0.2,
    keep_if_all_hit: bool = True,
    tf_to_grid=None,
) -> MapFilterResult:
    """Lọc toàn bộ các mode của một người theo bản đồ / local costmap.

    - modes: [M, H, 2] (tọa độ tương lai x_1..x_H trong frame dự báo, thường là odom).
    - weights: [M] trọng số tương ứng (sẽ được chuẩn hóa về tổng = 1).
    - tf_to_grid: (translation, quaternion) chuyển từ frame dự báo -> grid.frame_id, hoặc None nếu cùng frame.
    """
    modes_arr = np.asarray(modes, dtype=float)
    w_arr = np.asarray(weights, dtype=float).clip(min=0.0)
    m = len(modes_arr)
    if m == 0:
        return MapFilterResult(modes_arr.copy(), w_arr.copy(), np.zeros(0, dtype=bool), 0, False)
    if w_arr.sum() > 0.0:
        w_arr = w_arr / w_arr.sum()
    else:
        w_arr = np.full(m, 1.0 / m, dtype=float)

    if grid is None:
        return MapFilterResult(modes_arr.copy(), w_arr.copy(), np.zeros(m, dtype=bool), 0, False)

    clipped = np.empty_like(modes_arr)
    hits = np.zeros(m, dtype=bool)
    for i in range(m):
        clipped[i], hits[i] = clip_mode_to_grid(
            cur_xy, modes_arr[i], grid, step_m=step_m, tf_to_grid=tf_to_grid,
        )

    if not hits.any():
        return MapFilterResult(modes_arr.copy(), w_arr.copy(), hits, 0, False)

    if hits.all() and keep_if_all_hit:
        # Mục 1.3 bước 3: mọi mode đều chạm tường -> giữ nguyên (phòng bản đồ cũ / cửa vừa mở).
        return MapFilterResult(modes_arr.copy(), w_arr.copy(), hits, 0, True)

    scale = max(0.0, float(hit_weight_scale))
    new_w = np.where(hits, w_arr * scale, w_arr)
    total = float(new_w.sum())
    if total > 0.0:
        new_w = new_w / total
    else:
        new_w = w_arr.copy()

    order = np.argsort(-new_w, kind="stable")
    return MapFilterResult(
        modes=clipped[order],
        weights=new_w[order],
        hit_mask=hits[order],
        n_clipped=int(hits.sum()),
        all_hit_kept=False,
    )
