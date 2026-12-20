#!/usr/bin/env python3
"""Reach a Nav2 goal -> take one RGB photo -> upload it to the web server.

Watches /navigate_to_pose/_action/status, so goals from any source (website
bridge, RViz, room click, navigate_to_room.py) are covered. After SUCCEEDED it
waits `settle_s` for the robot to stop, takes the first camera frame newer
than that, encodes a JPEG and POSTs it (contract: dynamuhsim_control/goal_snapshot.py).
Room recognition is done by the web server, not here.

Undelivered photos go to an outbox and are re-sent every `retry_interval_s`.
Manual test: ros2 service call /goal_snapshot_node/capture std_srvs/srv/Trigger
"""
import json
import queue
import threading
import time
import uuid

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from dynamuhsim_control.goal_snapshot import (
    MIN_TOKEN_LENGTH, GoalTracker, Outbox, build_metadata, load_token, nearest_room,
    upload_with_retry,
)
from dynamuhsim_control.semantic_map import ROOMS_TOPIC, yaw_from_quaternion
from dynamuhsim_control.semantic_map_ros import LATCHED_QOS


def image_to_bgr(msg: Image) -> np.ndarray:
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
    if msg.encoding not in channels:
        raise ValueError(f"Unsupported color encoding {msg.encoding}")
    n = channels[msg.encoding]
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * n]
    img = img.reshape(msg.height, msg.width, n)
    if msg.encoding == "rgb8":
        return img[:, :, ::-1]
    if msg.encoding == "rgba8":
        return img[:, :, 2::-1]
    if msg.encoding == "bgra8":
        return img[:, :, :3]
    if msg.encoding == "mono8":
        return img[:, :, 0]
    return img


class GoalSnapshotNode(Node):
    def __init__(self):
        super().__init__("goal_snapshot_node")
        p = self.declare_parameter
        p("upload_url", "")                       # http://<PC_LAN_IP>:8000/api/robot/room-captures
        p("token_file", "~/.dynamuhsim/room_capture.token")
        p("token_env", "PBL6_ROOM_CAPTURE_TOKEN")
        p("robot_name", "PBL6-01")
        p("map_name", "")
        p("color_topic", "/camera/camera/color/image_raw")
        p("status_topic", "/navigate_to_pose/_action/status")
        p("map_frame", "map")
        p("base_frame", "base_footprint")
        p("settle_s", 1.0)
        p("capture_timeout_s", 3.0)
        p("jpeg_quality", 92)
        p("room_match_m", 1.0)
        p("upload_attempts", 3)
        p("upload_timeout_s", 10.0)
        p("retry_interval_s", 30.0)
        p("outbox_dir", "~/.dynamuhsim/room_captures")

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.url = str(g("upload_url")).strip()
        self.token = load_token(str(g("token_file")), str(g("token_env")))
        self.robot_name = str(g("robot_name"))
        self.map_name = str(g("map_name"))
        self.map_frame, self.base_frame = str(g("map_frame")), str(g("base_frame"))
        self.settle = float(g("settle_s"))
        self.capture_timeout = float(g("capture_timeout_s"))
        self.jpeg_quality = int(g("jpeg_quality"))
        self.room_match = float(g("room_match_m"))
        self.attempts = int(g("upload_attempts"))
        self.upload_timeout = float(g("upload_timeout_s"))
        self.retry_interval = float(g("retry_interval_s"))
        self.outbox = Outbox(str(g("outbox_dir")))

        if not self.url:
            self.get_logger().warn("upload_url is empty: photos are only kept in the outbox")
        elif not self.url.startswith(("http://", "https://")):
            raise ValueError("upload_url must start with http:// or https://")
        if self.url and len(self.token) < MIN_TOKEN_LENGTH:
            self.get_logger().error(
                f"No upload token (>= {MIN_TOKEN_LENGTH} chars) in {g('token_file')} or ${g('token_env')}: "
                "photos are only kept in the outbox")

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lock = threading.Lock()
        self.latest = None
        self.rooms = {}
        self.tracker = GoalTracker(self.get_clock().now().nanoseconds * 1e-9)
        self.jobs = queue.Queue()
        self.events = self.create_publisher(String, "/goal_snapshot/events", 10)

        self.create_subscription(Image, g("color_topic"), self.on_image,
                                 QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String, ROOMS_TOPIC, self.on_rooms, LATCHED_QOS)
        self.create_subscription(
            GoalStatusArray, g("status_topic"), self.on_status,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger, "~/capture", self.on_manual)

        self.running = True
        self.worker = threading.Thread(target=self.worker_loop, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f"Goal snapshot ready: {g('status_topic')} -> {g('color_topic')} -> "
            f"{self.url or '(outbox only)'}; pending in outbox: {len(self.outbox.items())}")

    # ------------------------------------------------------------ callbacks
    def on_image(self, msg: Image):
        with self.lock:
            self.latest = msg

    def on_rooms(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.rooms = data.get("rooms") or {}
            if not self.map_name:
                self.map_name = data.get("map") or ""
        except (ValueError, AttributeError):
            pass

    def on_status(self, msg: GoalStatusArray):
        statuses = [(bytes(s.goal_info.goal_id.uuid).hex(), s.status,
                     Time.from_msg(s.goal_info.stamp).nanoseconds * 1e-9) for s in msg.status_list]
        now = self.get_clock().now().nanoseconds * 1e-9
        for goal_id in self.tracker.update(statuses):
            self.get_logger().info(f"Nav2 goal {goal_id[:8]} succeeded: capturing in {self.settle:.1f}s")
            self.jobs.put(("nav_goal_succeeded", goal_id, now))

    def on_manual(self, _request, response):
        now = self.get_clock().now().nanoseconds * 1e-9
        capture_id = "manual-" + uuid.uuid4().hex
        self.jobs.put(("manual", capture_id, now))
        response.success, response.message = True, f"queued {capture_id}"
        return response

    # --------------------------------------------------------------- worker
    def worker_loop(self):
        while self.running and rclpy.ok():
            try:
                trigger, ident, t0 = self.jobs.get(timeout=self.retry_interval)
            except queue.Empty:
                self.flush_outbox()
                continue
            try:
                self.capture_and_send(trigger, ident, t0)
            except Exception as error:   # noqa: BLE001 - keep the worker alive
                if not self.running or not rclpy.ok():
                    break
                self.get_logger().error(f"Capture failed: {error}")
                self.emit(ident, "failed", message=str(error))

    def wait_frame(self, not_before_s: float):
        deadline = time.monotonic() + self.settle + self.capture_timeout
        while self.running and time.monotonic() < deadline:
            with self.lock:
                msg = self.latest
            if msg is not None and Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 >= not_before_s:
                return msg
            time.sleep(0.05)
        return None

    def robot_pose(self, stamp: Time):
        for when in (stamp, Time()):
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, when,
                                                     timeout=Duration(seconds=0.2))
                t, q = tf.transform.translation, tf.transform.rotation
                return t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)
            except TransformException:
                continue
        return None

    def capture_and_send(self, trigger, ident, t0):
        settle = self.settle if trigger == "nav_goal_succeeded" else 0.0
        msg = self.wait_frame(t0 + settle)
        if msg is None:
            raise RuntimeError(f"no camera frame newer than goal success + {settle:.1f}s "
                               f"(is the camera running? use_camera:=true)")
        stamp = Time.from_msg(msg.header.stamp)
        bgr = image_to_bgr(msg)
        ok, jpeg = cv2.imencode(".jpg", np.ascontiguousarray(bgr),
                                [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            raise RuntimeError("JPEG encoding failed")
        pose = self.robot_pose(stamp)
        expected = nearest_room(self.rooms, pose[0], pose[1], self.room_match) if pose else None
        # capture_id = Nav2 goal UUID (hex) so the server can dedupe retries per goal.
        metadata = build_metadata(
            ident, trigger, ident if trigger == "nav_goal_succeeded" else None, self.robot_name,
            stamp.nanoseconds * 1e-9, t0 if trigger == "nav_goal_succeeded" else None,
            msg.width, msg.height, msg.header.frame_id, pose, self.map_name, expected)
        self.deliver(jpeg.tobytes(), metadata)

    def deliver(self, jpeg: bytes, metadata: dict, from_outbox=None) -> bool:
        cid = metadata["capture_id"]
        hint = f" near {metadata['expected_room']['name']}" if metadata.get("expected_room") else ""
        if not self.url or len(self.token) < MIN_TOKEN_LENGTH:
            if from_outbox is None:
                self.outbox.put(jpeg, metadata)
                self.get_logger().warn(f"Capture {cid[:16]}{hint} kept in outbox (no upload_url/token)")
                self.emit(cid, "queued", message="upload not configured")
            return False
        result = upload_with_retry(self.url, self.token, jpeg, metadata, self.attempts,
                                   timeout_s=self.upload_timeout)
        if result.ok:
            if from_outbox is not None:
                self.outbox.done(from_outbox)
            self.get_logger().info(f"Uploaded capture {cid[:16]}{hint} ({len(jpeg) // 1024} KiB, HTTP {result.status})")
            self.emit(cid, "uploaded", result.status)
            return True
        if result.retryable:
            if from_outbox is None:
                self.outbox.put(jpeg, metadata)
            self.get_logger().warn(f"Upload of {cid[:16]} failed ({result.status or result.message}); "
                                   f"queued for retry every {self.retry_interval:.0f}s")
            self.emit(cid, "queued", result.status, result.message)
        else:
            if from_outbox is not None:
                self.outbox.fail(from_outbox)
            else:
                self.outbox.put(jpeg, metadata)
                self.outbox.fail(self.outbox.pending / f"{cid}.json")
            self.get_logger().error(f"Server refused capture {cid[:16]}: HTTP {result.status} {result.message[:200]}")
            self.emit(cid, "failed", result.status, result.message)
        return False

    def flush_outbox(self):
        if not self.url or len(self.token) < MIN_TOKEN_LENGTH:
            return
        for meta_path in self.outbox.items():
            if not self.running:
                return
            try:
                jpeg, metadata = self.outbox.load(meta_path)
            except (OSError, ValueError):
                self.outbox.fail(meta_path)
                continue
            if not self.deliver(jpeg, metadata, from_outbox=meta_path):
                return   # server still unreachable: try again next interval

    def emit(self, capture_id, status, http_status=None, message=""):
        self.events.publish(String(data=json.dumps({
            "capture_id": capture_id, "status": status, "http_status": http_status,
            "message": str(message)[:300]}, ensure_ascii=False)))

    def destroy_node(self):
        self.running = False
        if self.worker.is_alive():
            self.worker.join(timeout=2.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = GoalSnapshotNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
