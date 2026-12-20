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
    _, warnings = validate_rooms_file(str(path), "/x/other_map.yaml")
    assert "other_map.yaml" in warnings[0]

    path.write_text("frame_id: odom\nrooms: {}\n")
    with pytest.raises(ValueError):
        validate_rooms_file(str(path))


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


def test_proposals_round_trip_confirm_and_reject(tmp_path):
    semantic = SemanticMap("a.yaml")
    semantic.set_room("101", 1, 1, 0)
    semantic.propose("E2.104", 4.0, 0.9, 1.57, sign_x=4.0, sign_y=1.7, votes=4.0,
                     goal_status="ok", bad=float("nan"), nested={"x": 1})
    path = semantic.save(str(tmp_path / "a_rooms.yaml"))
    loaded = SemanticMap.load(path)
    assert loaded.proposed["E2.104"].info == {"sign_x": 4.0, "sign_y": 1.7, "votes": 4.0, "goal_status": "ok"}
    assert "E2.104" not in loaded.rooms
    _, warnings = validate_rooms_file(path)
    assert "E2.104" in warnings[0]

    loaded.confirm_proposal("E2.104")
    assert loaded.get("E2.104").x == 4.0 and not loaded.proposed
    loaded.propose("E2.105", 1, 1, 0)
    assert loaded.reject_proposal("E2.105") and not loaded.reject_proposal("E2.105")
    assert "proposed" not in loaded.to_dict()
    with pytest.raises(KeyError):
        loaded.confirm_proposal("nope")
