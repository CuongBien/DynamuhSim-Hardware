from pathlib import Path
import math
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dynamuhsim_control.semantic_map import (  # noqa: E402
    SemanticMap, map_name_for_rooms, quaternion_from_yaw, rooms_path_for_map,
    validate_room_name, validate_rooms_file, yaw_from_quaternion,
)


def test_round_trip_save_and_load(tmp_path):
    semantic = SemanticMap("corridor_new.yaml")
    semantic.set_room("102", 5.8, 1.25, 1.57)
    semantic.set_room(101, 2.35, 1.25, 1.57)
    semantic.set_room("lab-A", 0.0, 0.0, 4.0)  # yaw normalised into (-pi, pi]
    path = semantic.save(str(tmp_path / "maps" / "corridor_new_rooms.yaml"))

    data = yaml.safe_load(Path(path).read_text())
    assert data["map"] == "corridor_new.yaml"
    assert data["frame_id"] == "map"
    assert list(data["rooms"]) == ["101", "102", "lab-A"]  # numeric order first
    assert data["rooms"]["101"] == {"x": 2.35, "y": 1.25, "yaw": 1.57}

    loaded = SemanticMap.load(path)
    assert loaded.get("lab-A").yaw == pytest.approx(4.0 - 2 * math.pi, abs=1e-3)
    assert not list(tmp_path.glob("maps/*.tmp"))


def test_edit_operations():
    semantic = SemanticMap()
    semantic.set_room("101", 1, 2, 0)
    semantic.rename_room("101", "101A")
    assert "101" not in semantic.rooms and semantic.get("101A").x == 1
    semantic.set_room("102", 0, 0, 0)
    with pytest.raises(ValueError):
        semantic.rename_room("101A", "102")
    assert semantic.delete_room("101A") and not semantic.delete_room("nope")
    with pytest.raises(KeyError):
        semantic.get("999")


@pytest.mark.parametrize("bad", ["", "a b", "x" * 33, "../etc", "-1"])
def test_rejects_bad_room_names(bad):
    with pytest.raises(ValueError):
        validate_room_name(bad)


@pytest.mark.parametrize("pose", [{"x": "1", "y": 0}, {"x": float("nan"), "y": 0}, {"x": True, "y": 0}, {"y": 0}])
def test_rejects_bad_poses(pose):
    with pytest.raises(ValueError):
        SemanticMap.from_dict({"rooms": {"101": pose}})


def test_paths_and_validation(tmp_path):
    assert rooms_path_for_map("/m/corridor_new.yaml") == "/m/corridor_new_rooms.yaml"
    assert map_name_for_rooms("/m/corridor_new_rooms.yaml") == "corridor_new.yaml"
    assert map_name_for_rooms("/m/other.yaml") == ""

    path = tmp_path / "corridor_new_rooms.yaml"
    SemanticMap("corridor_new.yaml", rooms={}).save(str(path))
    _, warnings = validate_rooms_file(str(path), str(tmp_path / "corridor_new.yaml"))
    assert warnings == [f"Rooms file {path} contains no rooms"]

    semantic = SemanticMap.load(str(path))
    semantic.set_room("101", 1, 1, 0)
    semantic.save(str(path))
    with pytest.raises(ValueError, match="other_map.yaml"):
        validate_rooms_file(str(path), "/x/other_map.yaml")
    with pytest.raises(ValueError, match="other_map.yaml"):
        SemanticMap.load_or_new(str(path), "other_map.yaml")

    path.write_text("frame_id: odom\nrooms: {}\n")
    with pytest.raises(ValueError):
        validate_rooms_file(str(path))


def test_reject_occupancy_yaml_as_room_storage(tmp_path):
    path = tmp_path / "corridor.yaml"
    path.write_text("image: corridor.pgm\nresolution: 0.03\n")
    with pytest.raises(ValueError, match="_rooms.yaml"):
        SemanticMap.load_or_new(str(path))


def test_load_or_new_keeps_existing_rooms(tmp_path):
    path = tmp_path / "a_rooms.yaml"
    assert SemanticMap.load_or_new(str(path), "a.yaml").rooms == {}
    SemanticMap("a.yaml", rooms={}).save(str(path))
    semantic = SemanticMap.load_or_new(str(path))
    semantic.set_room("101", 1, 2, 3)
    semantic.save(str(path))
    assert SemanticMap.load_or_new(str(path)).get("101").y == 2


@pytest.mark.parametrize("yaw", [0.0, 1.57, -2.5, math.pi - 1e-6])
def test_quaternion_yaw_round_trip(yaw):
    assert yaw_from_quaternion(*quaternion_from_yaw(yaw)) == pytest.approx(yaw, abs=1e-9)


def test_mark_then_go_to_room_over_ros(tmp_path, monkeypatch):
    """Real Jazzy TF, room node and NavigateToPose action, without motors."""
    import time

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionServer
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    from scripts import room_marker_node

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF")
    path = tmp_path / "floor_rooms.yaml"
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "map", "base_footprint"
    tf.transform.translation.x = 1.25
    tf.transform.rotation.w = 1.0
    rclpy.init(args=["--ros-args", "-p", f"rooms_file:={path}"], domain_id=178)
    try:
        editor = room_marker_node.RoomMarkerNode()
        tf.header.stamp = editor.get_clock().now().to_msg()
        editor.tf_buffer.set_transform(tf, "test")
        editor.execute({"op": "mark", "room": "E2.104"})
        assert SemanticMap.load(str(path)).get("E2.104").x == 1.25
        with pytest.raises(RuntimeError, match="disabled"):
            editor.execute({"op": "goto", "room": "E2.104"})
        editor.destroy_node()
    finally:
        rclpy.try_shutdown()

    goals = []

    def execute(goal):
        goals.append(goal.request.pose)
        goal.abort() if len(goals) == 1 else goal.succeed()
        return NavigateToPose.Result()

    def wait_for(condition):
        deadline = time.monotonic() + 5
        while not condition() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert condition()

    action = "/test_rooms/navigate"
    rclpy.init(args=["--ros-args", "-p", f"rooms_file:={path}", "-p", "mode:=navigate",
                     "-p", f"navigate_action:={action}"], domain_id=178)
    executor = SingleThreadedExecutor()
    try:
        mock_nav = Node("test_navigation")
        nav_server = ActionServer(mock_nav, NavigateToPose, action, execute)
        rooms = room_marker_node.RoomMarkerNode()
        for node in (mock_nav, rooms):
            executor.add_node(node)
        wait_for(rooms.navigator.client.server_is_ready)
        with pytest.raises(RuntimeError, match="read-only"):
            rooms.execute({"op": "delete", "room": "E2.104"})
        for _ in range(2):  # a failed goal must not block the next one
            rooms.execute({"op": "goto", "room": "E2.104"})
            wait_for(lambda: rooms.navigator.room is None)
        assert [(g.header.frame_id, g.pose.position.x) for g in goals] == [("map", 1.25)] * 2
        nav_server.destroy()
    finally:
        for node in executor.get_nodes():
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()
