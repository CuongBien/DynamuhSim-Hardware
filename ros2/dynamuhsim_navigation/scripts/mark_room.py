#!/usr/bin/env python3
"""Mark semantic rooms while mapping (needs room_marker_node in mode:=edit).

  mark_room.py 101                     # capture TF map->base_footprint as room 101
  mark_room.py 101 --x 2.3 --y 1.2 --yaw 1.57   # set a pose by hand
  mark_room.py --delete 101
  mark_room.py --rename 101 101A
  mark_room.py --list
  mark_room.py --confirm E2.104        # accept a room proposed by room OCR (E11)
  mark_room.py --reject E2.104
  mark_room.py                         # interactive prompt (fastest while driving)

confirm/reject/list also work while navigation runs (room_marker_node mode:=navigate).
"""
import argparse
import json
import shlex
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from dynamuhsim_control.semantic_map import COMMAND_TOPIC, RESULT_TOPIC, SemanticMap
from dynamuhsim_control.semantic_map_ros import COMMAND_QOS, encode, new_request_id


HELP = """Commands:
  <room>  | mark <room>        mark the robot's current pose as <room>
  set <room> <x> <y> <yaw>     set a pose by hand (map frame, yaw in rad)
  del <room>                   delete a room
  mv <old> <new>               rename a room
  ls                           list rooms and OCR proposals
  ok <room> | no <room>        confirm / reject an OCR-proposed room
  save [path]                  save (or save a copy to path)
  help | q"""


class SemanticClient(Node):
    def __init__(self):
        super().__init__("mark_room_cli")
        self.pub = self.create_publisher(String, COMMAND_TOPIC, COMMAND_QOS)
        self.results = {}
        self.create_subscription(String, RESULT_TOPIC, self.on_result, COMMAND_QOS)

    def on_result(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict) and data.get("id"):
            self.results[data["id"]] = data

    def wait_for_server(self, timeout=5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.pub.get_subscription_count() > 0 and self.count_publishers(RESULT_TOPIC) > 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def call(self, request: dict, timeout=6.0) -> dict:
        if not self.wait_for_server():
            return {"ok": False, "message": "room_marker_node is not running "
                    "(start slam.launch.py use_semantic_map:=true rooms_file:=...)"}
        request["id"] = new_request_id()
        deadline = time.monotonic() + timeout
        next_send = 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_send:  # resend: the node answers duplicates from cache
                self.pub.publish(String(data=encode(request)))
                next_send = time.monotonic() + 1.0
            rclpy.spin_once(self, timeout_sec=0.05)
            if request["id"] in self.results:
                return self.results.pop(request["id"])
        return {"ok": False, "message": "No answer from room_marker_node (timeout)"}


def print_rooms(rooms: dict):
    if not rooms:
        print("  (no rooms yet)")
        return
    semantic = SemanticMap(rooms={})
    for name, pose in rooms.items():
        semantic.set_room(name, pose["x"], pose["y"], pose["yaw"])
    for name in semantic.sorted_names():
        p = semantic.rooms[name]
        print(f"  {name:>8}: x={p.x:7.2f}  y={p.y:7.2f}  yaw={p.yaw:6.2f}")


def report(result: dict, show_rooms=False) -> bool:
    mark = "OK " if result.get("ok") else "ERR"
    print(f"[{mark}] {result.get('message', '')}")
    if show_rooms and "rooms" in result:
        print_rooms(result["rooms"])
    if show_rooms and result.get("proposed"):
        print("  OCR proposals (confirm with: ok <room>):")
        for name, entry in result["proposed"].items():
            print(f"  {name:>8}? x={entry['x']:7.2f}  y={entry['y']:7.2f}  yaw={entry['yaw']:6.2f}"
                  f"  votes={entry.get('votes', '?')}  goal={entry.get('goal_status', '?')}")
    return bool(result.get("ok"))


def parse_line(line: str):
    parts = shlex.split(line)
    if not parts:
        return None
    cmd, args = parts[0].lower(), parts[1:]
    if cmd in ("mark", "m") and len(args) == 1:
        return {"op": "mark", "room": args[0]}
    if cmd == "set" and len(args) == 4:
        return {"op": "set", "room": args[0], "x": float(args[1]), "y": float(args[2]),
                "yaw": float(args[3])}
    if cmd in ("del", "delete", "rm") and len(args) == 1:
        return {"op": "delete", "room": args[0]}
    if cmd in ("mv", "rename") and len(args) == 2:
        return {"op": "rename", "room": args[0], "new": args[1]}
    if cmd in ("ok", "confirm") and len(args) == 1:
        return {"op": "confirm", "room": args[0]}
    if cmd in ("no", "reject") and len(args) == 1:
        return {"op": "reject", "room": args[0]}
    if cmd in ("ls", "list") and not args:
        return {"op": "list"}
    if cmd == "save" and len(args) <= 1:
        return {"op": "save", "path": args[0] if args else ""}
    if len(parts) == 1:
        return {"op": "mark", "room": parts[0]}
    raise ValueError("Unrecognised command. Type 'help'.")


def interactive(client: SemanticClient):
    print("Semantic room marking. Drive the robot in front of a door, face the door, then type")
    print("the room number and press Enter.\n" + HELP)
    report(client.call({"op": "list"}), show_rooms=True)
    while rclpy.ok():
        try:
            line = input("mark_room> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if line.lower() in ("q", "quit", "exit"):
            return
        if line.lower() in ("help", "h", "?"):
            print(HELP)
            continue
        try:
            request = parse_line(line)
        except ValueError as error:
            print(f"[ERR] {error}")
            continue
        if request is not None:
            report(client.call(request),
                   show_rooms=request["op"] in ("list", "delete", "rename", "confirm", "reject"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("room", nargs="?", help="room name to mark at the robot's current pose")
    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--delete", metavar="ROOM")
    parser.add_argument("--rename", nargs=2, metavar=("OLD", "NEW"))
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--confirm", metavar="ROOM", help="accept an OCR-proposed room")
    parser.add_argument("--reject", metavar="ROOM", help="drop an OCR-proposed room")
    args = parser.parse_args(remove_ros_args(argv if argv is not None else sys.argv)[1:])

    if args.delete:
        request = {"op": "delete", "room": args.delete}
    elif args.rename:
        request = {"op": "rename", "room": args.rename[0], "new": args.rename[1]}
    elif args.confirm:
        request = {"op": "confirm", "room": args.confirm}
    elif args.reject:
        request = {"op": "reject", "room": args.reject}
    elif args.list:
        request = {"op": "list"}
    elif args.room and (args.x is not None or args.y is not None):
        if args.x is None or args.y is None:
            parser.error("--x and --y must be given together")
        request = {"op": "set", "room": args.room, "x": args.x, "y": args.y, "yaw": args.yaw}
    elif args.room:
        request = {"op": "mark", "room": args.room}
    else:
        request = None

    rclpy.init()
    client = SemanticClient()
    try:
        if request is None:
            interactive(client)
            return 0
        return 0 if report(client.call(request), show_rooms=request["op"] != "mark") else 1
    except KeyboardInterrupt:
        return 130
    finally:
        client.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
