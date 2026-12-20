"""ROS helpers shared by room_marker_node.py and navigate_to_room.py."""
import json
import uuid

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from dynamuhsim_control.semantic_map import RoomPose, quaternion_from_yaw


LATCHED_QOS = QoSProfile(
    depth=1,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
COMMAND_QOS = QoSProfile(
    depth=20,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

STATUS_TEXT = {
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
}


def new_request_id() -> str:
    return uuid.uuid4().hex[:12]


def encode(payload: dict) -> str:
    return json.dumps(payload, ensure_ascii=False)


def room_pose_stamped(node, frame_id: str, pose: RoomPose) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = pose.x
    msg.pose.position.y = pose.y
    qx, qy, qz, qw = quaternion_from_yaw(pose.yaw)
    msg.pose.orientation.x = qx
    msg.pose.orientation.y = qy
    msg.pose.orientation.z = qz
    msg.pose.orientation.w = qw
    return msg


class RoomNavigator:
    """Thin NavigateToPose client: one active room goal at a time.

    Nav2 still does path planning, keepout filtering and obstacle avoidance;
    this only converts a room name into the stored goal pose.
    """

    def __init__(self, node, action_name: str = "/navigate_to_pose", on_done=None):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, action_name)
        self.on_done = on_done
        self.goal_handle = None
        self.room = None
        self.cancel_pending = False
        self._last_feedback_log = 0.0

    def send(self, room: str, frame_id: str, pose: RoomPose) -> bool:
        log = self.node.get_logger()
        if self.room is not None:
            log.warn(f"Goal for room {self.room} still active. Cancel it or wait for completion.")
            return False
        if not self.client.server_is_ready():
            log.warn("Nav2 /navigate_to_pose is not ready yet. Wait for Nav2 to become active.")
            return False
        goal = NavigateToPose.Goal()
        goal.pose = room_pose_stamped(self.node, frame_id, pose)
        self.room = room
        log.info(f"Sending goal for room {room}: x={pose.x:.2f} y={pose.y:.2f} yaw={pose.yaw:.2f}")
        future = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
        future.add_done_callback(lambda f, r=room: self._on_accepted(f, r))
        return True

    def cancel(self):
        if self.goal_handle is not None:
            self.node.get_logger().info(f"Cancelling goal for room {self.room}")
            return self.goal_handle.cancel_goal_async()
        if self.room is not None:
            self.cancel_pending = True
        return None

    def _on_accepted(self, future, room):
        log = self.node.get_logger()
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001 - report any transport failure
            log.error(f"Could not send goal for room {room}: {error}")
            self._finish(room, False, str(error))
            return
        if not handle.accepted:
            log.warn(f"Nav2 rejected the goal for room {room}")
            self._finish(room, False, "rejected")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, r=room: self._on_result(f, r))
        if self.cancel_pending:
            self.cancel()

    def _on_feedback(self, feedback_msg):
        now = self.node.get_clock().now().nanoseconds * 1e-9
        if now - self._last_feedback_log < 2.0:
            return
        self._last_feedback_log = now
        remaining = feedback_msg.feedback.distance_remaining
        self.node.get_logger().info(f"Room {self.room}: {remaining:.2f} m remaining")

    def _on_result(self, future, room):
        try:
            outcome = future.result()
        except Exception as error:  # noqa: BLE001
            self._finish(room, False, str(error))
            return
        status = STATUS_TEXT.get(outcome.status, f"status {outcome.status}")
        ok = outcome.status == GoalStatus.STATUS_SUCCEEDED
        error_msg = getattr(outcome.result, "error_msg", "")
        detail = status + (f" ({error_msg})" if error_msg else "")
        if ok:
            self.node.get_logger().info(f"Arrived at room {room}")
        else:
            self.node.get_logger().warn(f"Goal for room {room} ended: {detail}")
        self._finish(room, ok, detail)

    def _finish(self, room, ok, detail):
        self.goal_handle = None
        self.room = None
        self.cancel_pending = False
        if self.on_done is not None:
            self.on_done(room, ok, detail)
