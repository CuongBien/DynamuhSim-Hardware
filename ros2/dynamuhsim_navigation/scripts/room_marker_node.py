#!/usr/bin/env python3
"""Semantic room landmarks: storage, RViz display, drag-to-correct and click-to-go.

mode:=edit      (SLAM / correction) rooms are marked from TF map->base_footprint,
                draggable/rotatable in RViz and autosaved to rooms_file.
mode:=navigate  (Navigation) rooms are read-only; clicking a room in RViz sends
                a NavigateToPose goal.

Commands arrive as JSON on /semantic_map/command (see mark_room.py), results
are published on /semantic_map/result. The full map is latched on
/semantic_map/rooms and drawn on /semantic_map/markers (MarkerArray).
"""
from collections import OrderedDict
import json
import math
from pathlib import Path

from geometry_msgs.msg import Pose
from interactive_markers import InteractiveMarkerServer, MenuHandler
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import (
    InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker, MarkerArray,
)

from dynamuhsim_control.semantic_map import (
    COMMAND_TOPIC, INTERACTIVE_NAMESPACE, MARKERS_TOPIC, RESULT_TOPIC, ROOMS_TOPIC,
    SemanticMap, map_name_for_rooms, quaternion_from_yaw, yaw_from_quaternion,
)
from dynamuhsim_control.semantic_map_ros import (
    COMMAND_QOS, LATCHED_QOS, RoomNavigator, encode,
)


def _pose(x, y, yaw, z=0.0) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    qx, qy, qz, qw = quaternion_from_yaw(yaw)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw
    return pose


class RoomMarkerNode(Node):
    def __init__(self):
        super().__init__("room_marker_node")
        self.declare_parameter("rooms_file", "")
        self.declare_parameter("map_yaml", "")
        self.declare_parameter("mode", "edit")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("max_tf_age_s", 1.0)
        self.declare_parameter("navigate_action", "/navigate_to_pose")

        self.rooms_file = str(self.get_parameter("rooms_file").value).strip()
        self.mode = str(self.get_parameter("mode").value).strip().lower()
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.max_tf_age = float(self.get_parameter("max_tf_age_s").value)
        if self.mode not in ("edit", "navigate"):
            raise ValueError("mode must be 'edit' or 'navigate'")
        if not self.rooms_file:
            raise ValueError("rooms_file parameter is required, e.g. ~/maps/corridor_new_rooms.yaml")
        self.rooms_file = str(Path(self.rooms_file).expanduser().resolve())
        map_yaml = str(self.get_parameter("map_yaml").value).strip()
        map_name = Path(map_yaml).name if map_yaml else map_name_for_rooms(self.rooms_file)

        if self.mode == "edit":
            self.semantic = SemanticMap.load_or_new(self.rooms_file, map_name, self.frame_id)
        else:
            self.semantic = SemanticMap.load(self.rooms_file)
            self.semantic.check_map(map_name, self.frame_id)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.navigator = (RoomNavigator(self, str(self.get_parameter("navigate_action").value))
                          if self.mode == "navigate" else None)

        self.rooms_pub = self.create_publisher(String, ROOMS_TOPIC, LATCHED_QOS)
        self.markers_pub = self.create_publisher(MarkerArray, MARKERS_TOPIC, LATCHED_QOS)
        self.result_pub = self.create_publisher(String, RESULT_TOPIC, COMMAND_QOS)
        self.create_subscription(String, COMMAND_TOPIC, self.on_command, COMMAND_QOS)
        self.handled = OrderedDict()  # request id -> result, so client retries are idempotent

        self.im_server = InteractiveMarkerServer(self, INTERACTIVE_NAMESPACE)
        self.menu = MenuHandler()
        if self.mode == "edit":
            self.menu.insert("Xóa phòng này (delete)", callback=self.on_menu_delete)
        else:
            self.menu.insert("Đi đến phòng này (go)", callback=self.on_menu_goto)
            self.menu.insert("Hủy goal hiện tại (cancel)", callback=lambda _fb: self.navigator.cancel())

        self.publish_all()
        names = ", ".join(self.semantic.sorted_names()) or "(none)"
        self.get_logger().info(
            f"Semantic map [{self.mode}] {self.rooms_file} - rooms: {names}"
        )

    # ------------------------------------------------------------- commands
    def on_command(self, msg: String):
        try:
            request = json.loads(msg.data)
            if not isinstance(request, dict):
                raise ValueError("command must be a JSON object")
        except ValueError as error:
            self.get_logger().warn(f"Ignoring malformed command: {error}")
            return
        request_id = str(request.get("id", ""))
        if request_id and request_id in self.handled:
            self.result_pub.publish(String(data=self.handled[request_id]))
            return
        try:
            message = self.execute(request)
            result = {"id": request_id, "ok": True, "message": message}
        except (KeyError, ValueError, RuntimeError, OSError) as error:
            text = error.args[0] if isinstance(error, KeyError) and error.args else str(error)
            result = {"id": request_id, "ok": False, "message": str(text)}
            self.get_logger().warn(f"Command {request.get('op')} failed: {text}")
        result["rooms"] = self.semantic.to_dict()["rooms"]
        result["file"] = self.rooms_file
        encoded = encode(result)
        if request_id:
            self.handled[request_id] = encoded
            while len(self.handled) > 200:
                self.handled.popitem(last=False)
        self.result_pub.publish(String(data=encoded))

    def execute(self, request: dict) -> str:
        op = str(request.get("op", "")).lower()
        room = str(request.get("room", "")).strip()
        if op == "list":
            return f"{len(self.semantic.rooms)} room(s)"
        if op in ("goto", "cancel") and self.navigator is None:
            raise RuntimeError("Room goals are disabled while editing or mapping")
        if op == "goto":
            pose = self.semantic.get(room)
            if not self.navigator.send(room, self.frame_id, pose):
                raise RuntimeError("Nav2 /navigate_to_pose is not ready or a room goal is active")
            return f"Goal sent for room {room}"
        if op == "cancel":
            self.navigator.cancel()
            return "Cancel requested"
        if self.mode != "edit":
            raise RuntimeError(f"'{op}' needs room_marker_node mode:=edit (rooms are read-only)")

        if op == "mark":
            x, y, yaw = self.robot_pose()
            name = self.semantic.set_room(room, x, y, yaw)
            message = f"Marked room {name} at x={x:.2f} y={y:.2f} yaw={yaw:.2f} (from TF)"
        elif op == "set":
            name = self.semantic.set_room(room, request.get("x"), request.get("y"),
                                          request.get("yaw", 0.0))
            pose = self.semantic.rooms[name]
            message = f"Set room {name} at x={pose.x:.2f} y={pose.y:.2f} yaw={pose.yaw:.2f}"
        elif op == "delete":
            if not self.semantic.delete_room(room):
                raise KeyError(f"Room '{room}' does not exist")
            message = f"Deleted room {room}"
        elif op == "rename":
            new = self.semantic.rename_room(room, request.get("new", ""))
            message = f"Renamed room {room} -> {new}"
        elif op == "save":
            target = str(request.get("path") or "").strip()
            if target:
                if Path(target).expanduser().exists():
                    raise ValueError("Use a new filename for a copy")
                saved = self.semantic.save(target)
                return f"Saved a copy to {saved}"
            message = "Saved"
        else:
            raise ValueError(f"Unknown op '{op}'")
        self.save()
        self.publish_all()
        self.get_logger().info(message)
        return message

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.frame_id, self.base_frame, Time(), timeout=Duration(seconds=0.5)
            )
        except TransformException as error:
            raise RuntimeError(
                f"No TF {self.frame_id} -> {self.base_frame}: {error}. Is SLAM running?"
            ) from error
        stamp = Time.from_msg(tf.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        if stamp.nanoseconds > 0 and age > self.max_tf_age:
            raise RuntimeError(
                f"TF {self.frame_id} -> {self.base_frame} is {age:.1f}s old (> {self.max_tf_age}s). "
                "Check that SLAM and odometry are running."
            )
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def save(self):
        try:
            self.semantic.save(self.rooms_file)
        except OSError as error:
            self.semantic.rooms = self.saved_rooms.copy()
            self.publish_all()
            raise RuntimeError(f"Room changes not saved: {error}") from error

    # -------------------------------------------------------------- display
    def publish_all(self):
        self.saved_rooms = self.semantic.rooms.copy()
        self.rooms_pub.publish(String(data=self.semantic.to_json()))
        self.publish_markers()
        self.im_server.clear()
        for name in self.semantic.sorted_names():
            self.im_server.insert(self.interactive_marker(name), feedback_callback=self.on_feedback)
            self.menu.apply(self.im_server, name)
        self.im_server.applyChanges()

    def publish_markers(self):
        array = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.frame_id
        clear.action = Marker.DELETEALL
        array.markers.append(clear)
        stamp = self.get_clock().now().to_msg()
        for index, name in enumerate(self.semantic.sorted_names()):
            room = self.semantic.rooms[name]
            for kind in ("arrow", "disc", "label"):
                marker = Marker()
                marker.header.frame_id = self.frame_id
                marker.header.stamp = stamp
                marker.ns = f"room_{kind}"
                marker.id = index
                marker.action = Marker.ADD
                if kind == "arrow":
                    marker.type = Marker.ARROW
                    marker.pose = _pose(room.x, room.y, room.yaw, 0.05)
                    marker.scale.x, marker.scale.y, marker.scale.z = 0.45, 0.07, 0.07
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.55, 0.0, 1.0
                elif kind == "disc":
                    marker.type = Marker.CYLINDER
                    marker.pose = _pose(room.x, room.y, 0.0, 0.01)
                    marker.scale.x, marker.scale.y, marker.scale.z = 0.35, 0.35, 0.02
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.1, 0.6, 1.0, 0.6
                else:
                    marker.type = Marker.TEXT_VIEW_FACING
                    marker.pose = _pose(room.x, room.y, 0.0, 0.45)
                    marker.text = name
                    marker.scale.z = 0.32
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 1.0, 1.0, 1.0
                array.markers.append(marker)
        self.markers_pub.publish(array)

    def interactive_marker(self, name) -> InteractiveMarker:
        room = self.semantic.rooms[name]
        marker = InteractiveMarker()
        marker.header.frame_id = self.frame_id
        marker.name = name
        marker.description = ""
        marker.scale = 0.6
        marker.pose = _pose(room.x, room.y, room.yaw)

        handle = Marker()
        handle.type = Marker.CYLINDER
        handle.scale.x, handle.scale.y, handle.scale.z = 0.45, 0.45, 0.03
        handle.color.r, handle.color.g, handle.color.b, handle.color.a = 0.2, 1.0, 0.4, 0.25

        # Control axis = Z (plane XY): quaternion (0, 1/sqrt2, 0, 1/sqrt2).
        s = 1.0 / math.sqrt(2.0)
        body = InteractiveMarkerControl()
        body.orientation.w, body.orientation.y = s, s
        body.always_visible = True
        body.markers.append(handle)
        if self.mode == "edit":
            body.name = "move"
            body.interaction_mode = InteractiveMarkerControl.MOVE_PLANE
            marker.controls.append(body)
            rotate = InteractiveMarkerControl()
            rotate.name = "rotate"
            rotate.orientation.w, rotate.orientation.y = s, s
            rotate.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
            marker.controls.append(rotate)
        else:
            body.name = "goto"
            body.interaction_mode = InteractiveMarkerControl.BUTTON
            marker.controls.append(body)
        return marker

    # ------------------------------------------------------- RViz feedback
    def on_feedback(self, feedback: InteractiveMarkerFeedback):
        name = feedback.marker_name
        if name not in self.semantic.rooms:
            return
        if self.mode == "navigate":
            if feedback.event_type == InteractiveMarkerFeedback.BUTTON_CLICK:
                self.goto(name)
            return
        if feedback.event_type not in (InteractiveMarkerFeedback.POSE_UPDATE,
                                       InteractiveMarkerFeedback.MOUSE_UP):
            return
        p, q = feedback.pose.position, feedback.pose.orientation
        self.semantic.set_room(name, p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.publish_markers()
        if feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            try:
                self.save()
            except RuntimeError as error:
                self.get_logger().error(str(error))
                return
            self.saved_rooms = self.semantic.rooms.copy()
            self.rooms_pub.publish(String(data=self.semantic.to_json()))
            room = self.semantic.rooms[name]
            self.get_logger().info(
                f"Corrected room {name}: x={room.x:.2f} y={room.y:.2f} yaw={room.yaw:.2f} (saved)"
            )

    def on_menu_delete(self, feedback):
        if self.semantic.delete_room(feedback.marker_name):
            try:
                self.save()
            except RuntimeError as error:
                self.get_logger().error(str(error))
                return
            self.get_logger().info(f"Deleted room {feedback.marker_name}")
            self.publish_all()

    def on_menu_goto(self, feedback):
        self.goto(feedback.marker_name)

    def goto(self, name):
        try:
            self.navigator.send(name, self.frame_id, self.semantic.get(name))
        except KeyError as error:
            self.get_logger().warn(str(error))

    def destroy_node(self):
        self.im_server.shutdown()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = RoomMarkerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
