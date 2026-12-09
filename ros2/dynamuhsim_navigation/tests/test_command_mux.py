from pathlib import Path
import ast
import math
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dynamuhsim_control.arbiter import ZERO  # noqa: E402
from dynamuhsim_control.command_mux import CommandMultiplexer  # noqa: E402


class FakeClock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def test_multiplexer_priority_preemption_and_release_hold():
    clk = FakeClock()
    mux = CommandMultiplexer(clock=clk, web_timeout_s=0.35, teleop_timeout_s=0.45,
                             nav_timeout_s=0.50, release_hold_s=0.25)
    assert mux.output() == ("idle", ZERO)

    assert mux.submit("nav2", (0.15, 0.0, 0.0))
    assert mux.output() == ("nav2", (0.15, 0.0, 0.0))

    # Teleop preempts Nav2 cleanly.
    assert mux.submit("teleop", (0.20, 0.0, 0.30))
    assert mux.output() == ("teleop", (0.20, 0.0, 0.30))

    # Website overrides Teleop and Nav2.
    assert mux.submit("website", (0.0, 0.12, 0.0))
    assert mux.output() == ("website", (0.0, 0.12, 0.0))

    # Website stops explicitly -> brief hold ZERO before lower source resumes.
    assert mux.submit("website", ZERO)
    assert mux.output() == ("hold", ZERO)
    clk.t += 0.26
    assert mux.output() == ("teleop", (0.20, 0.0, 0.30))

    # Teleop expires -> falls back to active Nav2 if still fresh.
    mux.submit("nav2", (0.15, 0.0, 0.0))
    clk.t += 0.46
    assert mux.output() == ("nav2", (0.15, 0.0, 0.0))


def test_multiplexer_rejects_invalid_and_unsupported_axes():
    clk = FakeClock()
    mux = CommandMultiplexer(clock=clk)
    assert mux.submit("teleop", (0.18, 0.0, 0.0))
    assert mux.output() == ("teleop", (0.18, 0.0, 0.0))
    assert not mux.submit("teleop", (math.nan, 0.0, 0.0))
    assert mux.output() == ("idle", ZERO)
    assert mux.submit("teleop", (0.18, 0.0, 0.0))
    assert not mux.submit("teleop", (0.18, 0.0, 0.0), has_unsupported_axes=True)
    assert mux.output() == ("idle", ZERO)


def test_no_bypass_and_web_bridge_supervision_wiring():
    root = Path(__file__).resolve().parents[1]
    mux_src = (root / "scripts/cmd_mux_node.py").read_text()
    assert 'out_topic == "/dynamuhsim/cmd_vel"' in mux_src
    assert "/dynamuhsim/cmd_vel" in mux_src  # explicitly guarded against

    launch_src = (root / "launch/navigation.launch.py").read_text()
    assert '"cmd_mux_node.py"' in launch_src
    assert '"/cmd_vel_mux"' in launch_src

    ros_node_src = (root / "dynamuhsim_control/ros_node.py").read_text()
    tree = ast.parse(ros_node_src)
    pubs = [
        n for n in ast.walk(tree)
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "create_publisher"
    ]
    assert len(pubs) == 1

    web_service = Path("/home/wina_robot/pbl6-web-bridge/jetson_bridge/service.py")
    if web_service.exists():
        svc_src = web_service.read_text()
        assert "enable_traversability_supervisor" in svc_src
        assert "/cmd_vel_mux" in svc_src
        assert "create_publisher" not in svc_src


def test_command_owner_manual_lease_protected_from_nav_mux(monkeypatch):
    import importlib
    from types import SimpleNamespace as NS

    class Twist:
        def __init__(self):
            self.linear = NS(x=0., y=0., z=0.)
            self.angular = NS(x=0., y=0., z=0.)

    class FakeNode:
        def __init__(self, name):
            self.name = name
            self.params = {}

        def declare_parameter(self, name, value):
            self.params[name] = value

        def get_parameter(self, name):
            return NS(value=self.params[name])

        def create_timer(self, *_args):
            pass

        def get_logger(self):
            return NS(info=lambda _m: None)

        def get_name(self):
            return self.name

        def get_namespace(self):
            return "/"

        def get_subscriptions_info_by_topic(self, _t):
            return [NS(topic_type="geometry_msgs/msg/Twist")]

        def get_publishers_info_by_topic(self, _t):
            return []

        def create_publisher(self, *_args):
            return NS(publish=lambda _m: None)

        def create_subscription(self, *_args):
            return NS()

    monkeypatch.setitem(sys.modules, "rclpy.node", NS(Node=FakeNode))
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(
            QoSProfile=lambda **kw: NS(**kw),
            ReliabilityPolicy=NS(BEST_EFFORT=1),
            DurabilityPolicy=NS(VOLATILE=1),
            HistoryPolicy=NS(KEEP_LAST=1),
        ),
    )
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", NS(Twist=Twist))
    monkeypatch.setitem(sys.modules, "diagnostic_msgs.msg", NS(DiagnosticArray=object))
    sys.modules.pop("dynamuhsim_control.ros_node", None)
    mod = importlib.import_module("dynamuhsim_control.ros_node")
    try:
        owner = mod.CommandOwner(enable_output=True)
        owner.auto_authorize_nav = True
        owner.waiting_zero = False
        owner.policy.connectivity(True)
        lease = owner.policy.claim("manual")
        owner.policy.submit(lease, 1, (0.08, 0.0, 0.0))

        # Competing mux/Nav2 frame must NOT steal the active Website manual lease.
        competing = Twist()
        competing.linear.x = -0.05
        owner.on_nav(competing)
        assert owner.policy.source == "manual"
        assert owner.policy.lease == lease
        assert owner.policy.output() == (0.08, 0.0, 0.0)

        # Idle zero frame after STOP must NOT auto-claim autonomous.
        owner.policy.stop("Website STOP")
        owner.on_nav(Twist())
        assert owner.policy.source is None
        assert owner.policy.output() == ZERO
    finally:
        sys.modules.pop("dynamuhsim_control.ros_node", None)


def test_supervisor_sensor_loss_fails_stop(monkeypatch):
    import importlib
    from types import SimpleNamespace as NS

    class FakeNode:
        def __init__(self):
            self.in_topic = "/cmd_vel_mux"
            self.out_topic = "/dynamuhsim/cmd_vel"
            self._clock = 10_000_000_000

        def declare_parameter(self, _name, default):
            return NS(value=default)

        def resolve_topic_name(self, name):
            return name

        def create_publisher(self, *_args):
            return NS(publish=lambda _m: None)

        def create_subscription(self, *_args):
            return NS()

        def get_clock(self):
            return NS(now=lambda: NS(nanoseconds=self._clock))

    monkeypatch.setitem(sys.modules, "rclpy.qos", NS(qos_profile_sensor_data=10))
    monkeypatch.setitem(
        sys.modules,
        "diagnostic_msgs.msg",
        NS(DiagnosticArray=object, DiagnosticStatus=object, KeyValue=object),
    )
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", NS(TwistStamped=object))
    monkeypatch.setitem(sys.modules, "nav_msgs.msg", NS(OccupancyGrid=object, Odometry=object))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", NS(LaserScan=object))
    sys.modules.pop("dynamuhsim_control.traversability_safety_ros", None)
    mod = importlib.import_module("dynamuhsim_control.traversability_safety_ros")
    try:
        sup = mod.TraversabilitySupervisor(FakeNode(), lambda *_a: True)
        assert sup.evaluate((0.15, 0.0, 0.0)) == ("ODOMETRY_LOST", ZERO)
        import time as pytime
        sup.odom.append(mod.Odom(10_000_000_000, pytime.monotonic(), mod.Pose(0., 0., 0.), ZERO))
        # Missing ground/health/scan must fail closed to SENSOR_LOST -> ZERO.
        assert sup.evaluate((0.15, 0.0, 0.0)) == ("SENSOR_LOST", ZERO)
    finally:
        sys.modules.pop("dynamuhsim_control.traversability_safety_ros", None)
