"""Node dự báo quỹ đạo người bằng CVM cho SocialPredictionCritic và WindingCritic.

Rút gọn từ AI4Robotics@62cee62:ros/social_nav/social_nav/trajectory_predictor.py: chỉ còn CVM (như bài Winding
Through), một mode mỗi người, không conformal (luôn phát conformal_radius = 0). Giữ lọc mode theo bản đồ tĩnh
/map: trong hành lang, người đi về phía tường thì dự báo bị cắt tại tường thay vì xuyên qua.

Vào: tracks (HumanTrackArray), map (OccupancyGrid, latched, khi bật map_filter_enabled).
Ra: predictions (HumanPredictionArray, frame odom), prediction_markers (MarkerArray).
"""

from __future__ import annotations

from collections import deque

import numpy as np
import rclpy
from dynamuhsim_perception_msgs.msg import HumanPrediction, HumanPredictionArray, HumanTrackArray, PredictedMode
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from .cvm import CVMParams, predict_tracks
from .map_filter import GridMap, filter_modes_with_grid
from .ros_utils import CsvLogger, delete_all, line_marker, sec_to_stamp, stamp_to_sec, tf_to_tq


class CvmPredictorNode(Node):
    def __init__(self):
        super().__init__("trajectory_predictor")
        p = self.declare_parameter
        self.frame = p("target_frame", "odom").value
        rate = float(p("rate_hz", 5.0).value)
        cp = CVMParams()
        cp.dt = float(p("dt", cp.dt).value)
        cp.obs_len = int(p("obs_len", cp.obs_len).value)
        cp.pred_len = int(p("pred_len", cp.pred_len).value)
        cp.fit_len = int(p("cvm_fit_len", cp.fit_len).value)
        cp.max_gap = float(p("max_gap", cp.max_gap).value)
        cp.min_span = float(p("min_cvm_span", cp.min_span).value)
        cp.max_track_age = float(p("max_track_age", cp.max_track_age).value)
        self.cp = cp
        self.map_filter_enabled = bool(p("map_filter_enabled", True).value)
        self.map_topic = str(p("map_topic", "/map").value)
        self.map_occ_thresh = int(p("map_occupied_threshold", 65).value)
        self.map_step = float(p("map_filter_step_m", 0.05).value)
        self.map_weight_scale = float(p("map_filter_weight_scale", 0.2).value)
        self.map_keep_all_hit = bool(p("map_filter_keep_all_hit", True).value)
        self.log = CsvLogger(p("log_csv", "").value, ["t", "id", "mode", "weight", "xs", "ys"])

        self.hist: dict[int, deque] = {}
        self.t_tracks = None
        self.grid: GridMap | None = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(HumanPredictionArray, "predictions", 10)
        self.viz = self.create_publisher(MarkerArray, "prediction_markers", 10)
        self.create_subscription(HumanTrackArray, "tracks", self._on_tracks, 10)
        if self.map_filter_enabled:
            latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, self.map_topic, self._on_map, latched)
        self.create_timer(1.0 / rate, self._step)
        self.get_logger().info(f"CVM predictor: dt={cp.dt} H={cp.pred_len} map_filter={self.map_filter_enabled}")

    def _on_map(self, msg: OccupancyGrid):
        if msg.info.resolution <= 0.0 or msg.info.width == 0 or msg.info.height == 0:
            return
        try:
            self.grid = GridMap.from_ros_occupancy_grid(msg, occupied_threshold=self.map_occ_thresh)
        except ValueError as exc:
            self.get_logger().warning(f"Bỏ qua /map không hợp lệ: {exc}", throttle_duration_sec=5.0)

    def _on_tracks(self, msg: HumanTrackArray):
        if msg.header.frame_id != self.frame:
            self.get_logger().warning(f"tracks ở frame {msg.header.frame_id}, cần {self.frame}",
                                      throttle_duration_sec=5.0)
            return
        t = stamp_to_sec(msg.header.stamp)
        for tr in msg.tracks:
            d = self.hist.setdefault(int(tr.id), deque(maxlen=300))
            if d and t <= d[-1][0]:
                continue
            d.append((t, tr.position.x, tr.position.y))
        self.t_tracks = t
        for k in [k for k, d in self.hist.items() if t - d[-1][0] > 5.0]:
            del self.hist[k]

    def _grid_tf(self):
        """(grid, tf odom -> frame của grid) hoặc (None, None) nếu chưa có map / TF."""
        g = self.grid
        if g is None:
            return None, None
        if not g.frame_id or g.frame_id == self.frame:
            return g, None
        try:
            tf = self.tf_buffer.lookup_transform(g.frame_id, self.frame, Time())
            return g, tf_to_tq(tf)
        except TransformException as exc:
            self.get_logger().warning(f"TF {self.frame}->{g.frame_id} chưa sẵn sàng: {exc}",
                                      throttle_duration_sec=5.0)
            return None, None

    def _step(self):
        if self.t_tracks is None:
            return
        t_now = self.t_tracks
        results = predict_tracks(self.hist, t_now, self.cp)
        grid, tf_to_grid = self._grid_tf() if self.map_filter_enabled else (None, None)
        out = HumanPredictionArray()
        out.header.frame_id = self.frame
        out.header.stamp = sec_to_stamp(t_now)
        out.predictor = "cvm"
        out.conformal_radius = [0.0] * (self.cp.pred_len + 1)
        markers = MarkerArray()
        markers.markers.append(delete_all(self.frame))
        for tid, (cur, fut) in results.items():
            modes, mw = fut[None], np.ones(1)
            if grid is not None:
                res = filter_modes_with_grid(cur, modes, mw, grid, step_m=self.map_step,
                                             hit_weight_scale=self.map_weight_scale,
                                             keep_if_all_hit=self.map_keep_all_hit, tf_to_grid=tf_to_grid)
                modes, mw = res.modes, res.weights
            hp = HumanPrediction(id=int(tid), learned=False)
            for k, (mode, wk) in enumerate(zip(modes, mw)):
                xs = [float(cur[0])] + [float(v) for v in mode[:, 0]]
                ys = [float(cur[1])] + [float(v) for v in mode[:, 1]]
                hp.modes.append(PredictedMode(weight=float(wk), dt=float(self.cp.dt), x=xs, y=ys))
                markers.markers.append(line_marker("pred", int(tid) * 10 + k, self.frame, out.header.stamp,
                                                   xs, ys, 0.1, (1.0, 0.5, 0.0, 0.8)))
                self.log.row(f"{t_now:.4f}", tid, k, f"{wk:.3f}", " ".join(f"{v:.3f}" for v in xs),
                             " ".join(f"{v:.3f}" for v in ys))
            out.humans.append(hp)
        self.pub.publish(out)
        self.viz.publish(markers)

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = CvmPredictorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
