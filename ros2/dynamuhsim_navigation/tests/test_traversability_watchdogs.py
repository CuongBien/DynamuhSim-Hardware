"""Exercise the ROS supervisor's actual decisions without starting a ROS graph."""
from collections import deque
from pathlib import Path
import sys
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dynamuhsim_control.arbiter import ZERO
from dynamuhsim_control.traversability_safety import GroundGrid, GroundMemory, Pose, TraversabilityPolicy
from dynamuhsim_control.traversability_safety_ros import Observation, Odom, TraversabilitySupervisor


def supervisor(monkeypatch):
    monkeypatch.setitem(TraversabilitySupervisor.evaluate.__globals__, "monotonic", lambda: 10.0)
    guard = TraversabilitySupervisor.__new__(TraversabilitySupervisor)
    guard._now = lambda: 10_000_000_000
    guard.odom_timeout = 0.5
    guard.ground_timeout = guard.scan_timeout = 1.0
    guard.health_timeout = 3.0
    guard.hazard_timeout = 1.2
    guard.floor_memory_timeout = 2.5
    guard.policy = TraversabilityPolicy([(.14, .12), (.14, -.12), (-.14, -.12), (-.14, .12)], .8, True, .25)
    guard.require_observed_floor = False
    pose = Pose(0., 0., 0.)
    guard.odom = deque([Odom(10_000_000_000, 10.0, pose, ZERO)])
    grid = GroundGrid(Pose(-.6, -.6, 0.), .06, 20, 20, (0,) * 400, frozenset())
    guard.ground = Observation(10_000_000_000, 10.0, grid)
    guard.ground_memory = GroundMemory()
    guard._composed_cache = None
    guard.recent_hazards = []
    guard.health = guard.scan = (10_000_000_000, 10.0, True)
    return guard


@pytest.mark.parametrize('fault', ['camera', 'ground', 'scan', 'odom', 'health_missing'])
def test_sensor_faults_block_requested_motion_and_clear_previous_acceptance(monkeypatch, fault):
    guard = supervisor(monkeypatch)
    command = (.1, .03, .1)
    assert guard.evaluate(command) == ('SAFE', command)
    if fault == 'camera':
        guard.health = (10_000_000_000, 10., False)
    elif fault == 'ground':
        guard.ground = Observation(8_000_000_000, 8.0, guard.ground.grid)
    elif fault == 'scan':
        guard.scan = (8_000_000_000, 8., True)
    elif fault == 'odom':
        guard.odom.clear()
    else:
        guard.health = None
    assert guard.evaluate(command) == ('ODOMETRY_LOST' if fault == 'odom' else 'SENSOR_LOST', ZERO)
    # The gate must discard a previously accepted nonzero output on a fault.
    guard.monitor_timeout = .35
    guard.pending = {}
    guard.last_accepted = (1, 10.0, command)
    guard.last_request = None
    guard.last_stamp = 0
    guard._monitor_ready = lambda: True
    guard._diagnostic = Mock()
    guard.pre_pub = Mock()
    assert guard.submit(command, 1, True) is False
    assert guard.last_accepted is None
    guard.pre_pub.publish.assert_not_called()


def test_diagnostics_distinguish_idle_from_motion_blocked_by_unknown_floor(monkeypatch):
    guard = supervisor(monkeypatch)
    guard.node = Mock()
    guard.node.get_clock().now().to_msg.return_value = Time(sec=10)
    guard.diag_pub = Mock()
    guard.last_status = None
    guard.next_diagnostic = 0.0
    guard.ground_mode = "FALLBACK_Z"

    guard._diagnostic("GROUND_UNKNOWN", "ready", ZERO, ZERO)
    guard.node.get_logger().warning.assert_not_called()

    guard._diagnostic("GROUND_UNKNOWN", "ready", (.05, 0., 0.), ZERO)
    guard.node.get_logger().warning.assert_called_once()
    diagnostic = guard.diag_pub.publish.call_args.args[0].status[0]
    values = {item.key: item.value for item in diagnostic.values}
    assert values["ground_mode"] == "FALLBACK_Z"
    assert float(values["vx_requested"]) == .05
    assert float(values["vx_limit"]) == 0.0


def test_flat_floor_demo_still_requires_live_floor_and_stops_at_evidence(monkeypatch):
    guard = supervisor(monkeypatch)
    guard.require_observed_floor = True
    guard.policy.strict = False
    guard.policy.caution_scale = 0.65
    command = (.12, 0., 0.)
    empty = (-1,) * 400
    known_at_distance = empty[:217] + (0,) + empty[218:]
    hazard_ahead = known_at_distance[:213] + (100,) + known_at_distance[214:]

    for cells, hazards, expected in (
        (empty, frozenset(), ("SENSOR_LOST", ZERO)),
        (known_at_distance, frozenset(), ("CAUTION", (.078, 0., 0.))),
        (hazard_ahead, frozenset({213}), ("EDGE_DETECTED", ZERO)),
    ):
        grid = GroundGrid(Pose(-.6, -.6, 0.), .06, 20, 20, cells, hazards)
        guard._composed_cache = None
        guard.ground = Observation(10_000_000_000, 10., grid)
        assert guard.evaluate(command) == expected
