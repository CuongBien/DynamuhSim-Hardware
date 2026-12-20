#!/usr/bin/env python3
"""Reach a Nav2 goal -> take one RGB photo -> upload it to the web server.

Watches /navigate_to_pose/_action/status, so goals from any source (website
bridge, RViz, room click, navigate_to_room.py) are covered. After SUCCEEDED it
waits `settle_s`, captures one JPEG from the dedicated USB webcam and queues
it for upload (contract: dynamuhsim_control/goal_snapshot.py).
Room recognition is done by the web server, not here.

Undelivered photos go to an outbox and are re-sent every `retry_interval_s`.
Manual test: ros2 service call /goal_snapshot_node/capture std_srvs/srv/Trigger
"""
import json
import queue
import threading
import uuid

import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from dynamuhsim_control.goal_snapshot import (
    MIN_TOKEN_LENGTH, GoalTracker, Outbox, build_metadata, load_token, nearest_room,
    upload_with_retry,
)
from dynamuhsim_control.room_camera import DEFAULT_CAMERA_NAME, capture_webcam
from dynamuhsim_control.semantic_map import ROOMS_TOPIC, yaw_from_quaternion
from dynamuhsim_control.semantic_map_ros import LATCHED_QOS


class GoalSnapshotNode(Node):
    def __init__(self):
        super().__init__("goal_snapshot_node")
        p = self.declare_parameter
        p("upload_url", "")                       # http://<PC_LAN_IP>:8000/api/robot/room-captures
        p("token_file", "~/.dynamuhsim/room_capture.token")
        p("token_env", "PBL6_ROOM_CAPTURE_TOKEN")
        p("robot_name", "PBL6-01")
        p("map_name", "")
        p("camera_name", DEFAULT_CAMERA_NAME)
        p("status_topic", "/navigate_to_pose/_action/status")
        p("map_frame", "map")
        p("base_frame", "base_footprint")
        p("settle_s", 1.0)
        p("capture_timeout_s", 5.0)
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
        self.camera_name = str(g("camera_name")).strip()
        self.settle = float(g("settle_s"))
        self.capture_timeout = float(g("capture_timeout_s"))
        self.jpeg_quality = int(g("jpeg_quality"))
        self.room_match = float(g("room_match_m"))
        self.attempts = int(g("upload_attempts"))
        self.upload_timeout = float(g("upload_timeout_s"))
        self.retry_interval = float(g("retry_interval_s"))
        self.outbox = Outbox(str(g("outbox_dir")))

        if not self.camera_name or self.capture_timeout <= 0 or self.retry_interval <= 0 or self.settle < 0:
            raise ValueError("Check camera_name, capture_timeout_s, retry_interval_s and settle_s")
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
        self.rooms = {}
        self.tracker = GoalTracker(self.get_clock().now().nanoseconds * 1e-9)
        self.jobs = queue.Queue()
        self.events = self.create_publisher(String, "/goal_snapshot/events", 10)

        self.create_subscription(String, ROOMS_TOPIC, self.on_rooms, LATCHED_QOS)
        self.create_subscription(
            GoalStatusArray, g("status_topic"), self.on_status,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger, "~/capture", self.on_manual)

        self.stop = threading.Event()
        self.upload_ready = threading.Event()
        self.worker = threading.Thread(target=self.capture_loop, daemon=True)
        self.uploader = threading.Thread(target=self.upload_loop, daemon=True)
        pending = len(self.outbox.items())
        self.worker.start()
        self.uploader.start()
        if pending:
            self.upload_ready.set()
        self.get_logger().info(
            f"Goal snapshot ready: {g('status_topic')} -> USB '{self.camera_name}' -> "
            f"{self.url or '(outbox only)'}; pending in outbox: {pending}")

    def on_rooms(self, msg: String):
        try:
            data = json.loads(msg.data)
            if self.map_name and data.get("map") and self.map_name != data["map"]:
                return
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

    def capture_loop(self):
        while not self.stop.is_set() and rclpy.ok():
            try:
                trigger, ident, t0 = self.jobs.get(timeout=0.25)
            except queue.Empty:
                continue
            try:
                if trigger == "nav_goal_succeeded":
                    delay = t0 + self.settle - self.get_clock().now().nanoseconds * 1e-9
                    if self.stop.wait(max(0.0, delay)):
                        break
                self.capture(trigger, ident, t0)
            except Exception as error:  # A missing or unplugged webcam must not stop later captures.
                if self.stop.is_set() or not rclpy.ok():
                    break
                self.get_logger().error(f"Capture failed: {error}")
                self.emit(ident, "failed", message=str(error))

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

    def capture(self, trigger, ident, t0):
        stamp_ns, width, height, jpeg = capture_webcam(
            self.camera_name, self.jpeg_quality, self.capture_timeout)
        if self.stop.is_set() or not rclpy.ok():
            return
        pose = self.robot_pose(Time(nanoseconds=stamp_ns, clock_type=self.get_clock().clock_type))
        expected = nearest_room(self.rooms, pose[0], pose[1], self.room_match) if pose else None
        automatic = trigger == "nav_goal_succeeded"
        metadata = build_metadata(
            ident, trigger, ident if automatic else None, self.robot_name,
            stamp_ns * 1e-9, t0 if automatic else None,
            width, height, "room_webcam", pose, self.map_name, expected)
        # Persist before starting HTTP. A slow server cannot delay the next photo,
        # and a restart retries the same JPEG and goal UUID, never another capture.
        self.outbox.put(jpeg, metadata)
        if self.url and len(self.token) >= MIN_TOKEN_LENGTH:
            self.upload_ready.set()
        else:
            self.get_logger().warn(f"Capture {ident[:16]} kept in outbox (no upload_url/token)")
            self.emit(ident, "queued", message="upload not configured")

    def upload_loop(self):
        if not self.url or len(self.token) < MIN_TOKEN_LENGTH:
            return
        while not self.stop.is_set() and rclpy.ok():
            self.upload_ready.wait(self.retry_interval)
            self.upload_ready.clear()
            try:
                self.flush_outbox()
            except Exception as error:
                if not self.stop.is_set() and rclpy.ok():
                    self.get_logger().error(f"Outbox error: {error}")

    def flush_outbox(self):
        for meta_path in self.outbox.items():
            if self.stop.is_set() or not rclpy.ok():
                return
            try:
                jpeg, metadata = self.outbox.load(meta_path)
                cid = metadata["capture_id"]
                if cid != meta_path.stem:
                    raise ValueError("capture_id differs from filename")
            except (OSError, ValueError, KeyError, TypeError) as error:
                self.get_logger().error(f"Invalid outbox entry {meta_path.name}: {error}")
                self.outbox.fail(meta_path)
                continue
            result = upload_with_retry(self.url, self.token, jpeg, metadata, self.attempts,
                                       timeout_s=self.upload_timeout)
            if self.stop.is_set() or not rclpy.ok():
                return
            if result.ok:
                self.outbox.done(meta_path)
                self.get_logger().info(f"Uploaded capture {cid[:16]} ({len(jpeg) // 1024} KiB, HTTP {result.status})")
                self.emit(cid, "uploaded", result.status)
            elif result.retryable:
                self.get_logger().warn(f"Upload of {cid[:16]} failed ({result.status or result.message}); "
                                       f"queued for retry in {self.retry_interval:.0f}s")
                self.emit(cid, "queued", result.status, result.message)
                return
            else:
                self.outbox.fail(meta_path)
                self.get_logger().error(f"Server refused capture {cid[:16]}: HTTP {result.status}")
                self.emit(cid, "failed", result.status, result.message)

    def emit(self, capture_id, status, http_status=None, message=""):
        self.events.publish(String(data=json.dumps({
            "capture_id": capture_id, "status": status, "http_status": http_status,
            "message": str(message)[:300]}, ensure_ascii=False)))

    def destroy_node(self):
        self.stop.set()
        self.upload_ready.set()
        self.worker.join(timeout=1.0)
        self.uploader.join(timeout=1.0)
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
