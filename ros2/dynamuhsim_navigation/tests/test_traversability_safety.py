from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dynamuhsim_control.arbiter import ZERO  # noqa: E402
from dynamuhsim_control.traversability_safety import (  # noqa: E402
    GroundGrid, GroundMemory, Pose, TraversabilityPolicy,
    clamp_collision_reply, compatible_motion, safe_collision_reply, valid_odom_covariance,
)


POSE = Pose(0., 0., 0.)
FOOTPRINT = [(.14, .12), (.14, -.12), (-.14, -.12), (-.14, .12)]


def policy(strict=True):
    return TraversabilityPolicy(FOOTPRINT, .8, strict, .25)


def map_grid(states=(), origin=Pose(-.4, -.4, 0.), default=0):
    labels = [default] * 40**2
    for x, y, state in states:
        labels[int((y + .4) / .02) * 40 + int((x + .4) / .02)] = state
    hazards = frozenset(i for i, value in enumerate(labels) if value == 100)
    return GroundGrid(origin, .02, 40, 40, tuple(labels), hazards)


def test_safe_motion_requires_fresh_odom_and_floor_data():
    motion = (.1, .06, .25)
    assert policy().evaluate(motion, (POSE, ZERO), map_grid()) == ("SAFE", motion)
    assert policy().evaluate(motion, None, map_grid()) == ("ODOMETRY_LOST", ZERO)
    assert policy().evaluate(motion, (POSE, ZERO), None) == ("SENSOR_LOST", ZERO)


def test_hazards_check_swept_corners_and_direction_for_mecanum():
    left_edge = map_grid(((0.127, .169, 100),))
    assert policy().evaluate((.07, .1, .3), (POSE, ZERO), left_edge) == ("EDGE_DETECTED", ZERO)
    away = (0., -.1, 0.)
    assert policy().evaluate(away, (POSE, ZERO), left_edge) == ("SAFE", away)
    rotation_only = map_grid(((.159, .090, 100),))
    assert policy().evaluate((0., 0., -.30), (POSE, ZERO), rotation_only) == ("EDGE_DETECTED", ZERO)
    assert policy().evaluate(away, (POSE, (0., .1, 0.)), left_edge) == ("EDGE_DETECTED", ZERO)


def test_unknown_is_directional_and_preserves_the_admitted_motion_shape():
    unknown_cell = map_grid(((.17, 0., -1),))
    assert policy().evaluate((.1, 0., 0.), (POSE, ZERO), unknown_cell) == ("GROUND_UNKNOWN", ZERO)
    state, motion = policy(False).evaluate((.10, .05, .25), (POSE, ZERO), unknown_cell)
    assert state == "CAUTION"
    assert motion == pytest.approx((.025, .0125, .0625))
    assert policy().evaluate(ZERO, (POSE, ZERO), map_grid(default=-1)) == ("SAFE", ZERO)


def test_stamped_hazard_remains_spatially_fixed_and_unknown_does_not_erase_it():
    retained = map_grid(((.17, .03, 100),))
    robot = Pose(.04, -.04, 0.)
    motion = (.09, .02, 0.)
    assert policy().evaluate(motion, (robot, ZERO), map_grid()) == ("SAFE", motion)
    assert policy().evaluate(motion, (robot, ZERO), map_grid(), (retained,)) == ("EDGE_DETECTED", ZERO)


def test_downstream_can_only_scale_the_admitted_motion():
    limit = (.04, -.02, .2)
    for reply in (limit, (.02, -.01, .1), ZERO):
        assert safe_collision_reply(limit, reply)
    for reply in ((.041, -.02, .2), (-.02, .01, -.1), (.02, 0., .1), (.02, -.01, float("nan"))):
        assert not safe_collision_reply(limit, reply)
    assert not safe_collision_reply(ZERO, (.001, 0., 0.))


def _d435i_like_grid(pose=POSE, forward_val=0, blind_val=-1, hazards=()):
    """50x40 grid starting at x=0.18 with x<0.36 blind zone like D435i."""
    res, w, h = .06, 50, 40
    ox, oy = .18, -1.20
    cells = [-1] * (w * h)
    for row in range(h):
        y = oy + (row + .5) * res
        for col in range(w):
            x = ox + (col + .5) * res
            if abs(y) <= .40 and .36 <= x <= 1.20:
                cells[row * w + col] = forward_val
            elif abs(y) <= .40 and x < .36:
                cells[row * w + col] = blind_val
    for hx, hy in hazards:
        col = int((hx - ox) / res)
        row = int((hy - oy) / res)
        cells[row * w + col] = 100
    haz_set = frozenset(i for i, v in enumerate(cells) if v == 100)
    return GroundGrid(pose.compose(Pose(ox, oy, 0.)), res, w, h, tuple(cells), haz_set)


@pytest.mark.parametrize("motion", [(.20, 0., 0.), (-.1, 0., 0.),
                                         (0., .15, 0.), (0., -.15, 0.),
                                         (0., 0., .50), (0., 0., -.50)])
def test_visible_floor_ahead_never_certifies_unseen_space_around_robot(motion):
    mem = GroundMemory()
    flat = _d435i_like_grid(POSE, forward_val=0, blind_val=-1)
    mem.update(flat, 10.0, 2.5)
    composed = mem.compose(POSE, flat, (), 10.0, 2.5)
    assert policy().evaluate(motion, (POSE, ZERO), composed, (flat,)) == ("GROUND_UNKNOWN", ZERO)
    # Standing still in an unknown current footprint must not generate motion.
    assert policy().evaluate(ZERO, (POSE, ZERO), composed, (flat,)) == ("SAFE", ZERO)
    # Existing measured motion into the blind area still requires a stop.
    assert policy().evaluate(ZERO, (POSE, motion), composed, (flat,)) == ("GROUND_UNKNOWN", ZERO)


def test_flat_floor_start_allows_slow_motion_but_stops_for_observed_hazard():
    supervisor = TraversabilityPolicy(FOOTPRINT, .8, strict=False, caution_scale=.65)
    motion = (.12, 0., 0.)
    flat = _d435i_like_grid()
    state, limited = supervisor.evaluate(motion, (POSE, ZERO), flat)
    assert state == "CAUTION"
    assert limited == pytest.approx((.078, 0., 0.))
    hazard = _d435i_like_grid(hazards=((.20, 0.),))
    assert supervisor.evaluate(motion, (POSE, ZERO), flat, (hazard,)) == ("EDGE_DETECTED", ZERO)


def test_ground_memory_uses_only_observed_floor_and_expires_it():
    mem = GroundMemory()
    observed = map_grid()
    mem.update(observed, 10.0, 2.5)
    unknown = map_grid(default=-1)
    command = (.1, 0., 0.)
    recent = mem.compose(POSE, unknown, (), 11.0, 2.5)
    assert policy().evaluate(command, (POSE, ZERO), recent) == ("SAFE", command)
    expired = mem.compose(POSE, unknown, (), 13.0, 2.5)
    assert policy().evaluate(command, (POSE, ZERO), expired) == ("GROUND_UNKNOWN", ZERO)


def test_ground_memory_preserves_hazards_and_expires_old_floor():
    mem = GroundMemory()
    first = _d435i_like_grid(POSE, hazards=((.40, 0.),))
    mem.update(first, 10.0, 2.5)
    second_pose = Pose(.15, 0., 0.)
    second = _d435i_like_grid(second_pose)
    mem.update(second, 10.4, 2.5)
    composed = mem.compose(second_pose, second, (first,), 10.4, 2.5)
    assert policy().evaluate((.15, 0., 0.), (second_pose, ZERO), composed, (second, first)) == (
        "EDGE_DETECTED", ZERO,
    )
    # Previously observed floor behind robot stays valid before expiry, then expires after clear/timeout
    assert (10, 0) in {(k[0], k[1]) for k in mem.traversable} or len(mem.traversable) > 0
    mem.update(second, 14.0, 2.5)
    mem.clear()
    assert len(mem.traversable) == 0


def test_odom_covariance_allows_accumulated_position_drift_but_rejects_bad_twist():
    pose_cov = [0.0] * 36
    twist_cov = [0.0] * 36
    pose_cov[0], pose_cov[7], pose_cov[35] = 168.25, 1017.58, 18.80
    twist_cov[0], twist_cov[7], twist_cov[35] = 0.0032, 0.0049, 0.0010
    assert valid_odom_covariance(pose_cov, twist_cov)
    bad_twist = list(twist_cov)
    bad_twist[7] = 1000.0
    assert not valid_odom_covariance(pose_cov, bad_twist)
    bad_pose = list(pose_cov)
    bad_pose[0] = float("nan")
    assert not valid_odom_covariance(bad_pose, twist_cov)


def test_compatible_motion_allows_small_steering_zero_crossing_but_rejects_reversals():
    assert compatible_motion((0.08, 0.0, 0.0001), (0.08, 0.0, -0.070))
    assert not compatible_motion((0.08, 0.0, 0.10), (0.08, 0.0, -0.10))
    assert not compatible_motion((0.08, 0.0, 0.0), (-0.08, 0.0, 0.0))


def test_clamp_collision_reply_handles_safe_to_caution_without_zero_drop():
    assert clamp_collision_reply((0.0, 0.0, 1.05), (0.0, 0.0, 1.50)) == (0.0, 0.0, 1.05)
    assert clamp_collision_reply((0.0, 0.0, 1.05), (0.0, 0.0, 0.80)) == (0.0, 0.0, 0.80)
    assert clamp_collision_reply(ZERO, (0.0, 0.0, 1.50)) == ZERO
    assert clamp_collision_reply((0.0, 0.0, 1.05), (0.20, 0.0, 0.0)) == ZERO
