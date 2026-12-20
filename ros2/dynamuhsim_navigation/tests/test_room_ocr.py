from pathlib import Path
import math
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dynamuhsim_control.room_ocr import (  # noqa: E402
    GridInfo, Observation, RoomNameFilter, RoomVoter, depth_at_box, is_free,
    pixel_to_ray, raycast_wall, standoff_goal, wall_normal,
)


@pytest.mark.parametrize("raw, room, status", [
    ("E2.104", "E2.104", "exact"),
    ("e2.105 ", "E2.105", "exact"),
    ("E2-104", "E2.104", "exact"),       # separator variants only
    ("E2104", "E2.104", "exact"),        # TrOCR-STR drops the dot
    ("E2.04", None, "rejected"),         # a digit is missing
    ("E2.1O4", "E2.104", "repaired"),
    ("32.104", "E2.104", "repaired"),     # E read as 3
    ("E2,1O4", "E2.104", "repaired"),
    ("109", None, "rejected"),
    ("EXIT", None, "rejected"),
    ("", None, "rejected"),
    ("E2.10", None, "rejected"),
    ("WC.NAM", None, "rejected"),
])
def test_room_name_filter_default_pattern(raw, room, status):
    result = RoomNameFilter()(raw)
    assert (result.room, result.status) == (room, status)


def test_room_name_filter_whitelist():
    f = RoomNameFilter(pattern=r"^[A-Z][0-9]+\.[0-9]{3}$", allowed=["E2.104", "E2.105", "E2.201"])
    assert f("E2.104").status == "exact"
    assert f("F2.104").room == "E2.104" and f("F2.104").status == "repaired"   # 1 edit
    assert f("E2.106").room in ("E2.104", "E2.105")                           # nearest known
    assert f("E2.999").room is None                                            # too far
    assert f("A1.111").room is None


def obs(t, room="E2.104", status="exact", sign=(1.0, 2.0), cam=(1.0, 0.0)):
    return Observation(t, room, status, 0.9, sign, cam)


def test_voter_confirms_after_votes_and_rearms():
    voter = RoomVoter(min_votes=3, min_frames=3, window_s=10, max_spread_m=0.5, rearm_s=20)
    assert voter.add(obs(0.0)) is None
    assert voter.add(obs(0.5, status="repaired")) is None
    assert voter.add(obs(1.0)) is None            # weight 2.5 < 3
    track = voter.add(obs(1.5, sign=(1.1, 2.0)))
    assert track is not None and track.sign_xy() == pytest.approx((1.0, 2.0))
    assert voter.add(obs(5.0)) is None            # already confirmed, still in view
    for t in (30.0, 30.5):
        assert voter.add(obs(t)) is None          # re-armed after 25 s unseen
    assert voter.add(obs(31.0)) is not None


def test_voter_window_and_spread():
    voter = RoomVoter(min_votes=3, min_frames=3, window_s=2, max_spread_m=0.5)
    voter.add(obs(0.0))
    voter.add(obs(1.0))
    assert voter.add(obs(5.0)) is None            # first two expired
    voter = RoomVoter(min_votes=3, min_frames=3, window_s=10, max_spread_m=0.5)
    voter.add(obs(0.0, sign=(0.0, 0.0)))
    voter.add(obs(0.5, sign=(5.0, 0.0)))
    assert voter.add(obs(1.0, sign=(5.1, 0.0))) is None   # inconsistent -> pruned
    assert voter.add(obs(1.5, sign=(5.0, 0.1))) is not None


def corridor(width_m=2.0, length_m=6.0, res=0.05):
    """Free corridor along x with walls at y=0 and y=width."""
    h, w = int(width_m / res) + 1, int(length_m / res)
    data = np.zeros((h, w), dtype=np.int8)
    data[0, :] = 100
    data[-1, :] = 100
    return GridInfo(data, res, 0.0, 0.0)


def test_geometry_helpers():
    ray = pixel_to_ray(320, 240, 600, 600, 320, 240)
    assert ray == pytest.approx([0, 0, 1])
    depth = np.zeros((480, 640), np.uint16)
    depth[100:140, 200:300] = 2500
    assert depth_at_box(depth, (200, 100, 300, 140)) == pytest.approx(2.5)
    assert depth_at_box(np.zeros((480, 640), np.uint16), (200, 100, 300, 140)) is None

    grid = corridor()
    hit = raycast_wall(grid, (3.0, 1.0), (0.0, 1.0))
    assert hit[1] == pytest.approx(2.0, abs=0.05)
    assert raycast_wall(grid, (3.0, 1.0), (1.0, 0.0)) is None   # leaves the map
    normal = wall_normal(grid, hit, (2.0, 1.0))
    assert normal == pytest.approx([0.0, -1.0], abs=1e-6)       # into the corridor
    assert is_free(grid, 3.0, 1.0, 0.25) and not is_free(grid, 3.0, 1.9, 0.25)


def test_standoff_goal_faces_wall_and_respects_clearance():
    grid = corridor()
    sign = (3.0, 2.0)
    x, y, yaw, status = standoff_goal(grid, sign, camera_xy=(1.5, 0.8), standoff=0.8, clearance=0.25)
    assert status == "ok"
    assert (x, y) == pytest.approx((3.0, 1.2), abs=0.03)        # perpendicular, not along the view ray
    assert yaw == pytest.approx(math.pi / 2, abs=0.05)

    narrow = corridor(width_m=0.9)
    x, y, yaw, status = standoff_goal(narrow, (3.0, 0.9), (2.0, 0.4), standoff=0.8, clearance=0.25)
    assert status == "shifted" and is_free(narrow, x, y, 0.25)

    x, y, yaw, status = standoff_goal(None, (0.0, 0.0), (1.0, 0.0), standoff=0.5)
    assert status == "unchecked" and (x, y) == pytest.approx((0.5, 0.0)) and abs(yaw) == pytest.approx(math.pi)
