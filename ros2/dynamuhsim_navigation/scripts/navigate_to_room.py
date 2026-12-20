#!/usr/bin/env python3
"""Send the robot to a semantic room with Nav2 NavigateToPose.

  navigate_to_room.py 102                       # rooms from /semantic_map/rooms
  navigate_to_room.py 102 --rooms ~/maps/corridor_new_rooms.yaml
  navigate_to_room.py --list
  navigate_to_room.py                           # pick a room from a menu

Ctrl+C while driving cancels the goal. Nav2 still plans the path, applies the
keepout mask and avoids people/obstacles; this tool only looks up the pose.
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from dynamuhsim_control.semantic_map import ROOMS_TOPIC, SemanticMap
from dynamuhsim_control.semantic_map_ros import LATCHED_QOS, RoomNavigator


class RoomGoalClient(Node):
    def __init__(self):
        super().__init__("navigate_to_room_cli")
        self.semantic = None
        self.done = None
        self.navigator = RoomNavigator(self, on_done=self.on_done)
        self.create_subscription(String, ROOMS_TOPIC, self.on_rooms, LATCHED_QOS)

    def on_rooms(self, msg):
        try:
            self.semantic = SemanticMap.from_dict(json.loads(msg.data))
        except ValueError as error:
            self.get_logger().warn(f"Bad {ROOMS_TOPIC} message: {error}")

    def on_done(self, room, ok, detail):
        self.done = (ok, detail)

    def wait_rooms(self, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while self.semantic is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.semantic is not None


def choose_room(semantic: SemanticMap):
    names = semantic.sorted_names()
    for index, name in enumerate(names, 1):
        print(f"  [{index}] Phòng {name}")
    try:
        answer = input("Chọn phòng (số thứ tự hoặc tên, Enter để thoát): ").strip()
    except (EOFError, KeyboardInterrupt):
        return None
    if not answer:
        return None
    if answer.isdigit() and answer not in semantic.rooms and 1 <= int(answer) <= len(names):
        return names[int(answer) - 1]
    return answer


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("room", nargs="?")
    parser.add_argument("--rooms", help="rooms YAML; default: read the latched /semantic_map/rooms topic")
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--no-wait", action="store_true", help="exit once Nav2 accepted the goal")
    parser.add_argument("--timeout", type=float, default=10.0, help="seconds to wait for Nav2 / rooms")
    args = parser.parse_args(remove_ros_args(argv if argv is not None else sys.argv)[1:])

    # Keep the ROS context alive on Ctrl+C until Nav2 acknowledges cancellation.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RoomGoalClient()
    try:
        if args.rooms:
            node.semantic = SemanticMap.load(args.rooms)
        elif not node.wait_rooms(args.timeout):
            print(f"No rooms on {ROOMS_TOPIC}. Start navigation.launch.py with rooms_file:=... "
                  "or pass --rooms FILE.")
            return 1
        semantic = node.semantic
        semantic.check_map("")
        if args.list:
            for name in semantic.sorted_names():
                p = semantic.rooms[name]
                print(f"  {name:>8}: x={p.x:7.2f}  y={p.y:7.2f}  yaw={p.yaw:6.2f}")
            return 0
        room = args.room or choose_room(semantic)
        if not room:
            return 0
        try:
            pose = semantic.get(room)
        except KeyError as error:
            print(error.args[0])
            return 1

        deadline = time.monotonic() + args.timeout
        while not node.navigator.client.server_is_ready() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.navigator.send(room, semantic.frame_id, pose):
            return 1
        while rclpy.ok() and node.done is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if args.no_wait and node.navigator.goal_handle is not None:
                print(f"Goal for room {room} accepted.")
                return 0
        return 0 if node.done and node.done[0] else 1
    except (ValueError, OSError) as error:
        print(error, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        if node.navigator.room is not None:
            node.navigator.cancel()
            deadline = time.monotonic() + 3.0
            while node.done is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if node.done is None:
                print("Nav2 did not confirm cancellation. Check the robot and use the motor cutoff.", file=sys.stderr)
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
