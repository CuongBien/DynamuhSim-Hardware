#!/usr/bin/env python3
"""E11 room-sign OCR while driving on an existing map.

RGB(+aligned depth) -> DBNet -> TrOCR -> room id filter -> sign position in
`map` (depth + CameraInfo + TF at the image stamp, or a ray cast on /map when
depth is missing) -> multi-frame vote -> stand-off goal checked on /map ->
`observe` command to room_marker_node (verify a known room / propose a new one).

Inference runs in a worker thread on the newest frame only, so a slow model
never queues stale images or blocks TF / camera callbacks.
"""
import json
import math
import threading
import time

import message_filters
import numpy as np
import rclpy
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from dynamuhsim_control.room_ocr import (
    GridInfo, Observation, RoomNameFilter, RoomVoter, depth_at_box, pixel_to_ray,
    raycast_wall, standoff_goal,
)
from dynamuhsim_control.semantic_map import COMMAND_TOPIC, RESULT_TOPIC
from dynamuhsim_control.semantic_map_ros import COMMAND_QOS, LATCHED_QOS, encode, new_request_id


def _quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _image_to_bgr(msg: Image) -> np.ndarray:
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
    if msg.encoding not in channels:
        raise ValueError(f"Unsupported color encoding {msg.encoding}")
    n = channels[msg.encoding]
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * n]
    img = img.reshape(msg.height, msg.width, n)
    if msg.encoding == "rgb8":
        return np.ascontiguousarray(img[:, :, ::-1])
    if msg.encoding == "rgba8":
        return np.ascontiguousarray(img[:, :, 2::-1])
    if msg.encoding == "bgra8":
        return np.ascontiguousarray(img[:, :, :3])
    if msg.encoding == "mono8":
        return np.repeat(img, 3, axis=2)
    return np.ascontiguousarray(img)


def _depth_to_array(msg: Image) -> np.ndarray:
    if msg.encoding in ("16UC1", "mono16"):
        dtype, size = np.uint16, 2
    elif msg.encoding == "32FC1":
        dtype, size = np.float32, 4
    else:
        raise ValueError(f"Unsupported depth encoding {msg.encoding}")
    arr = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // size)[:, : msg.width]
    return arr.byteswap() if msg.is_bigendian else arr


class RoomOcrNode(Node):
    def __init__(self):
        super().__init__("room_ocr_node")
        p = self.declare_parameter
        p("model_dir", "~/.dynamuhsim/models/room_ocr")
        p("device", "auto")
        p("fp16", True)
        p("det_providers", "auto")
        p("det_limit_side_len", 736)
        p("det_limit_type", "min")
        p("det_threads", 0)
        p("det_box_thresh", 0.5)
        p("max_boxes", 6)
        p("min_box_height_px", 8)
        p("min_sharpness", 0.0)
        p("max_rate_hz", 2.0)
        p("color_topic", "/camera/camera/color/image_raw")
        p("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        p("camera_info_topic", "/camera/camera/color/camera_info")
        p("use_depth", True)
        p("use_reliable_camera_qos", True)
        p("auto_enable_align_depth", True)
        p("camera_param_node", "/camera/camera")
        p("map_frame", "map")
        p("map_topic", "/map")
        p("tf_timeout_s", 0.15)
        p("max_sign_range_m", 6.0)
        p("room_pattern", r"^E2\.[0-9]{3}$")
        p("allowed_rooms", "")
        p("min_confidence", 0.5)
        p("min_votes", 3.0)
        p("min_frames", 3)
        p("vote_window_s", 20.0)
        p("max_spread_m", 0.8)
        p("rearm_s", 60.0)
        p("standoff_m", 0.8)
        p("clearance_m", 0.25)
        p("send_observations", True)
        p("debug_image", "auto")      # auto = only when someone subscribes; true; false

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.map_frame = g("map_frame")
        self.tf_timeout = Duration(seconds=float(g("tf_timeout_s")))
        self.min_period = 1.0 / max(0.05, float(g("max_rate_hz")))
        self.max_range = float(g("max_sign_range_m"))
        self.min_conf = float(g("min_confidence"))
        self.standoff = float(g("standoff_m"))
        self.clearance = float(g("clearance_m"))
        self.send_observations = bool(g("send_observations"))
        self.debug_mode = str(g("debug_image")).lower()
        self.use_depth = bool(g("use_depth"))
        self.name_filter = RoomNameFilter(
            pattern=g("room_pattern"),
            allowed=[r for r in str(g("allowed_rooms")).replace(";", ",").split(",") if r.strip()],
        )
        self.voter = RoomVoter(g("min_votes"), g("min_frames"), g("vote_window_s"),
                               g("max_spread_m"), g("rearm_s"))

        try:
            from dynamuhsim_control.room_ocr_engine import RoomOcrEngine
            t0 = time.monotonic()
            self.engine = RoomOcrEngine(
                model_dir=g("model_dir"), device=g("device"), fp16=bool(g("fp16")),
                det_providers=g("det_providers"), det_limit_side_len=int(g("det_limit_side_len")),
                det_limit_type=g("det_limit_type"), det_threads=int(g("det_threads")),
                box_thresh=float(g("det_box_thresh")), max_boxes=int(g("max_boxes")),
                min_box_height=int(g("min_box_height_px")), min_sharpness=float(g("min_sharpness")),
            )
        except ImportError as error:
            raise RuntimeError(
                f"{error}. Run this node with the room OCR Python environment "
                "(see README_ROOM_OCR.md: ~/.dynamuhsim/venvs/room_ocr)."
            ) from error
        self.get_logger().info(
            f"Room OCR loaded in {time.monotonic() - t0:.1f}s: {self.engine.describe()}")
        self._warm_up()

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.grid = None
        self.create_subscription(OccupancyGrid, g("map_topic"), self.on_map, LATCHED_QOS)

        self.command_pub = self.create_publisher(String, COMMAND_TOPIC, COMMAND_QOS)
        self.create_subscription(String, RESULT_TOPIC, self.on_result, COMMAND_QOS)
        self.pending_ids = set()
        self.detections_pub = self.create_publisher(String, "/room_ocr/detections", 10)
        self.debug_pub = self.create_publisher(Image, "/room_ocr/debug_image", 2)
        self.markers_pub = self.create_publisher(MarkerArray, "/room_ocr/markers", 5)

        if bool(g("use_reliable_camera_qos")):
            qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        else:
            qos = qos_profile_sensor_data
        subs = [message_filters.Subscriber(self, Image, g("color_topic"), qos_profile=qos)]
        if self.use_depth:
            subs.append(message_filters.Subscriber(self, Image, g("depth_topic"), qos_profile=qos))
        subs.append(message_filters.Subscriber(self, CameraInfo, g("camera_info_topic"), qos_profile=qos))
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, queue_size=10, slop=0.08)
        self.sync.registerCallback(self.on_frames)

        self.lock = threading.Lock()
        self.wakeup = threading.Event()
        self.latest = None
        self.frames_in = 0
        self.stats = {"frames": 0, "det_ms": 0.0, "rec_ms": 0.0, "reads": 0, "rooms": 0}
        self.stats_t0 = time.monotonic()
        self.running = True
        self.worker = threading.Thread(target=self.worker_loop, daemon=True)
        self.worker.start()
        self.create_timer(10.0, self.log_stats)

        self.align_param_node = g("camera_param_node")
        if self.use_depth and bool(g("auto_enable_align_depth")) and self.align_param_node:
            self.align_client = self.create_client(SetParameters, f"{self.align_param_node}/set_parameters")
            self.align_timer = self.create_timer(4.0, self.check_align_depth)
        self.get_logger().info(
            f"Listening on {g('color_topic')}" + (f" + {g('depth_topic')}" if self.use_depth else "")
            + f"; pattern {g('room_pattern')}; max {1.0 / self.min_period:.1f} Hz")

    def _warm_up(self):
        img = np.full((480, 640, 3), 200, np.uint8)
        try:
            self.engine.recognizer([img[:48, :160]])
            self.engine.detector(img)
        except Exception as error:   # noqa: BLE001 - warm-up must not kill the node
            self.get_logger().warn(f"Warm-up failed: {error}")

    # ------------------------------------------------------------ callbacks
    def on_map(self, msg: OccupancyGrid):
        q = msg.info.origin.orientation
        if abs(2.0 * math.atan2(q.z, q.w)) > 1e-3:
            self.get_logger().warn("Rotated /map origin is not supported; goals will be unchecked")
            return
        data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.grid = GridInfo(data, msg.info.resolution,
                             msg.info.origin.position.x, msg.info.origin.position.y)
        self.get_logger().info(f"Map {msg.info.width}x{msg.info.height} @ {msg.info.resolution} m")

    def on_frames(self, color, *rest):
        info = rest[-1]
        depth = rest[0] if self.use_depth else None
        with self.lock:
            self.latest = (color, depth, info)
            self.frames_in += 1
        self.wakeup.set()

    def on_result(self, msg: String):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get("id") in self.pending_ids:
            self.pending_ids.discard(data["id"])
            log = self.get_logger().info if data.get("ok") else self.get_logger().warn
            log(f"Semantic map: {data.get('message')}")

    def check_align_depth(self):
        if self.frames_in > 0 or not self.align_client.service_is_ready():
            if self.frames_in > 0:
                self.align_timer.cancel()
            return
        self.align_timer.cancel()
        self.get_logger().warn(f"No synced RGB+aligned depth yet; enabling align_depth on {self.align_param_node}")
        value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True)
        request = SetParameters.Request(parameters=[ParameterMsg(name="align_depth.enable", value=value)])
        self.align_client.call_async(request)

    # --------------------------------------------------------------- worker
    def worker_loop(self):
        last_stamp = None
        next_time = 0.0
        while self.running and rclpy.ok():
            if not self.wakeup.wait(timeout=0.5):
                continue
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            with self.lock:
                frame, self.latest = self.latest, None
                self.wakeup.clear()
            if frame is None:
                continue
            stamp = (frame[0].header.stamp.sec, frame[0].header.stamp.nanosec)
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            next_time = time.monotonic() + self.min_period
            try:
                self.process(*frame)
            except Exception as error:   # noqa: BLE001 - keep the worker alive
                if not self.running or not rclpy.ok():
                    break   # shutting down
                self.get_logger().error(f"Room OCR frame failed: {error}")

    def process(self, color: Image, depth_msg, info: CameraInfo):
        bgr = _image_to_bgr(color)
        depth = _depth_to_array(depth_msg) if depth_msg is not None else None
        if depth is not None and depth.shape[:2] != bgr.shape[:2]:
            self.get_logger().warn(
                f"Depth {depth.shape[1]}x{depth.shape[0]} is not aligned to color "
                f"{bgr.shape[1]}x{bgr.shape[0]}; using the map ray instead", throttle_duration_sec=30.0)
            depth = None
        reads, timings = self.engine(bgr)
        self.stats["frames"] += 1
        self.stats["det_ms"] += timings["det_ms"]
        self.stats["rec_ms"] += timings["rec_ms"]
        self.stats["reads"] += len(reads)

        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        stamp = Time.from_msg(color.header.stamp)
        stamp_s = stamp.nanoseconds * 1e-9
        tf = None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, color.header.frame_id, stamp, timeout=self.tf_timeout)
        except TransformException as error:
            if reads:
                self.get_logger().warn(
                    f"No TF {self.map_frame} <- {color.header.frame_id} at image time: {error}",
                    throttle_duration_sec=5.0)

        report, labels, markers = [], [], []
        for read in reads:
            name = self.name_filter(read.text)
            entry = {"text": read.text, "conf": round(read.confidence, 3),
                     "det": round(read.det_score, 3), "box": list(read.box),
                     "room": name.room, "status": name.status}
            ok = name.accepted and read.confidence >= self.min_conf
            labels.append(name.room if ok else f"x {read.text}")
            if ok and tf is not None:
                located = self.locate(read.box, depth, fx, fy, cx, cy, tf)
                if located is not None:
                    sign_xy, camera_xy, source = located
                    entry.update(sign=[round(v, 3) for v in sign_xy] if sign_xy else None,
                                 depth_source=source)
                    track = self.voter.add(Observation(
                        stamp_s, name.room, name.status, read.det_score * read.confidence,
                        sign_xy, camera_xy))
                    entry["votes"] = round(self.voter.tracks[name.room].weight(), 2)
                    if sign_xy:
                        markers.append((name.room, sign_xy))
                    if track is not None:
                        self.on_confirmed(track, stamp_s, source)
            report.append(entry)

        if reads:
            self.detections_pub.publish(String(data=json.dumps({
                "stamp": stamp_s, "timing_ms": {k: round(v, 1) for k, v in timings.items()},
                "reads": report, "pending_votes": self.voter.pending()}, ensure_ascii=False)))
        if markers:
            self.publish_sign_markers(markers, color.header.stamp)
        if self.debug_mode == "true" or (self.debug_mode == "auto" and self.debug_pub.get_subscription_count()):
            from dynamuhsim_control.room_ocr_engine import draw_reads
            vis = draw_reads(bgr, reads, labels)
            out = Image(header=color.header, height=vis.shape[0], width=vis.shape[1],
                        encoding="bgr8", is_bigendian=0, step=vis.shape[1] * 3, data=vis.tobytes())
            self.debug_pub.publish(out)

    def locate(self, box, depth, fx, fy, cx, cy, tf):
        """Sign (x, y) and camera (x, y) in the map frame, plus how the range was found."""
        x1, y1, x2, y2 = box
        u, v = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
        rot = _quat_to_matrix(tf.transform.rotation)
        t = tf.transform.translation
        cam = np.array([t.x, t.y, t.z])
        camera_xy = (float(cam[0]), float(cam[1]))
        ray = rot @ pixel_to_ray(u, v, fx, fy, cx, cy)
        if depth is not None:
            z = depth_at_box(depth, box, max_m=self.max_range)
            if z is not None:
                local = np.array([(u - cx) / fx * z, (v - cy) / fy * z, z])
                point = rot @ local + cam
                return (float(point[0]), float(point[1])), camera_xy, "depth"
        if self.grid is not None and np.hypot(ray[0], ray[1]) > 0.2:
            hit = raycast_wall(self.grid, camera_xy, ray[:2], self.max_range)
            if hit is not None:
                return hit, camera_xy, "map_ray"
        return None, camera_xy, "none"

    def on_confirmed(self, track, stamp_s, source):
        sign_xy = track.sign_xy()
        votes = round(track.weight(), 2)
        if sign_xy is None:
            self.get_logger().warn(
                f"Room {track.room} read {votes} times but its sign could not be located "
                "(no depth and no wall on /map along the ray); not sent")
            return
        gx, gy, gyaw, status = standoff_goal(self.grid, sign_xy, track.camera_xy(),
                                             self.standoff, self.clearance)
        self.get_logger().info(
            f"Room {track.room} confirmed ({votes} votes, {source}): sign=({sign_xy[0]:.2f}, "
            f"{sign_xy[1]:.2f}) goal=({gx:.2f}, {gy:.2f}, {gyaw:.2f}) [{status}]")
        self.stats["rooms"] += 1
        if not self.send_observations:
            return
        if status == "blocked":
            self.get_logger().warn(f"No free stand-off pose in front of {track.room}; proposing it anyway")
        request = {"op": "observe", "id": new_request_id(), "room": track.room,
                   "x": gx, "y": gy, "yaw": gyaw, "sign_x": float(sign_xy[0]),
                   "sign_y": float(sign_xy[1]), "votes": float(votes), "goal_status": status,
                   "stamp": round(stamp_s, 3), "depth_source": source}
        if self.command_pub.get_subscription_count() == 0:
            self.get_logger().warn("room_marker_node is not running: observation not stored")
            return
        self.pending_ids.add(request["id"])
        self.command_pub.publish(String(data=encode(request)))

    def publish_sign_markers(self, markers, stamp):
        array = MarkerArray()
        for k, (room, (x, y)) in enumerate(markers):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = "ocr_sign", hash(room) % 100000, Marker.SPHERE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.3
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.12
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.8, 0.9
            m.lifetime = Duration(seconds=5.0).to_msg()
            text = Marker()
            text.header = m.header
            text.ns, text.id, text.type, text.action = "ocr_text", m.id, Marker.TEXT_VIEW_FACING, Marker.ADD
            text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, 0.55
            text.pose.orientation.w = 1.0
            text.scale.z = 0.2
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = f"{room} ({self.voter.tracks[room].weight():.1f})"
            text.lifetime = m.lifetime
            array.markers += [m, text]
        self.markers_pub.publish(array)

    def log_stats(self):
        n = self.stats["frames"]
        elapsed = time.monotonic() - self.stats_t0
        if n:
            self.get_logger().info(
                f"OCR {n / elapsed:.2f} fps | DBNet {self.stats['det_ms'] / n:.0f} ms | "
                f"TrOCR {self.stats['rec_ms'] / n:.0f} ms/frame | reads {self.stats['reads']} | "
                f"rooms confirmed {self.stats['rooms']} | pending {self.voter.pending()}")
        elif self.frames_in == 0:
            self.get_logger().warn("No synchronized camera frames received yet", throttle_duration_sec=30.0)
        self.stats.update(frames=0, det_ms=0.0, rec_ms=0.0, reads=0)
        self.stats_t0 = time.monotonic()

    def destroy_node(self):
        self.running = False
        self.wakeup.set()
        if self.worker.is_alive():
            self.worker.join(timeout=3.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = RoomOcrNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
