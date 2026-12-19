"""Unit checks for E07 firmware diagnostics, deadband shaping, and Collision Monitor gating."""
import pytest
import importlib
import sys
import time
from types import SimpleNamespace as NS


def _load_ros_node(monkeypatch, with_cm=True):
    class Twist:
        def __init__(self):
            self.linear = NS(x=0.0, y=0.0, z=0.0)
            self.angular = NS(x=0.0, y=0.0, z=0.0)

    class Publisher:
        def __init__(self):
            self.sent = []

        def publish(self, msg):
            self.sent.append((msg.linear.x, msg.linear.y, msg.angular.z))

    class FakeNode:
        def __init__(self, name):
            self.name = name
            self.params = {}
            self.created = []

        def declare_parameter(self, name, value):
            self.params[name] = value

        def get_parameter(self, name):
            return NS(value=self.params[name])

        def create_timer(self, *args):
            pass

        def get_logger(self):
            return NS(info=lambda message: None)

        def get_name(self):
            return self.name

        def get_namespace(self):
            return "/"

        def get_subscriptions_info_by_topic(self, topic):
            return [NS(topic_type="geometry_msgs/msg/Twist")]

        def get_publishers_info_by_topic(self, topic):
            if topic == "/dynamuhsim/cmd_vel":
                return (
                    [NS(node_name=self.name, node_namespace="/", topic_type="geometry_msgs/msg/Twist")]
                    if self.created
                    else []
                )
            if topic == "/collision_monitor_state":
                return [NS(topic_type="nav2_msgs/msg/CollisionMonitorState")]
            if topic == "/dynamuhsim/diagnostics":
                return [NS(topic_type="diagnostic_msgs/msg/DiagnosticArray")]
            return [NS(topic_type="geometry_msgs/msg/Twist")]

        def create_publisher(self, *args):
            pub = Publisher()
            self.created.append(pub)
            return pub

        def create_subscription(self, *args):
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
    if with_cm:
        monkeypatch.setitem(sys.modules, "nav2_msgs.msg", NS(CollisionMonitorState=object))
    sys.modules.pop("dynamuhsim_control.ros_node", None)
    return importlib.import_module("dynamuhsim_control.ros_node")


def _diag(calibration="verified_pid_closed_loop", stop_reason="NONE"):
    vals = {
        "agent_connected": "true",
        "motor_enabled": "true",
        "calibration": calibration,
        "time_sync": "synced",
        "encoder_available": "ready ticks=0,0,0,0 inv=0,0,0,0",
        "stop_reason": stop_reason,
    }
    return NS(
        status=[
            NS(
                name="dynamuhsim_base",
                hardware_id="esp32-s3",
                values=[NS(key=k, value=v) for k, v in vals.items()],
            )
        ]
    )


def test_accepts_pid_closed_loop_diagnostics(monkeypatch):
    mod = _load_ros_node(monkeypatch)
    try:
        node = mod.CommandOwner(enable_output=True)
        node.discover()
        node.on_diag(_diag("verified_pid_closed_loop"))
        node.tick()
        assert node.safety_ok is True
        assert node.policy.ready is True
    finally:
        sys.modules.pop("dynamuhsim_control.ros_node", None)


def test_deadband_shaping_and_collision_monitor_gate(monkeypatch):
    mod = _load_ros_node(monkeypatch)
    try:
        node = mod.CommandOwner(enable_output=True, limits=(0.22, 0.15, 1.5))
        node.min_vx_active = 0.08
        node.min_vy_active = 0.10
        node.min_wz_active = 0.45
        node.vx_deadband = 0.04
        node.vy_deadband = 0.04
        node.wz_deadband = 0.10
        node.preserve_curvature = True
        node.auto_authorize_nav = True

        node.discover()
        node.on_diag(_diag("verified_pid_closed_loop"))
        node.tick()

        # Slow vx=0.05 should bump to 0.08 and scale wz proportionally (0.20 * 0.08/0.05 = 0.32)
        cmd = NS(linear=NS(x=0.05, y=0.0, z=0.0), angular=NS(x=0.0, y=0.0, z=0.20))
        node.on_nav(cmd)
        node.tick()
        vx, vy, wz = node.created[0].sent[-1]
        assert round(vx, 4) == 0.08
        assert round(wz, 4) == 0.32

        # When CollisionMonitor signals APPROACH (action_type=3), deadband boost must stop boosting
        node.on_collision_state(NS(action_type=3))
        node.on_nav(NS(linear=NS(x=0.05, y=0.0, z=0.0), angular=NS(x=0.0, y=0.0, z=0.0)))
        node.tick()
        vx_cm, _, _ = node.created[0].sent[-1]
        assert round(vx_cm, 4) == 0.05

        # Below vx_deadband (0.026) cuts completely to 0.0
        node.on_nav(NS(linear=NS(x=0.026, y=0.0, z=0.0), angular=NS(x=0.0, y=0.0, z=0.0)))
        node.tick()
        assert node.created[0].sent[-1] == (0.0, 0.0, 0.0)
    finally:
        sys.modules.pop("dynamuhsim_control.ros_node", None)


def test_mecanum_boost_keeps_translation_direction(monkeypatch):
    """Website path (not collision-checked): canonical control_owner.yaml shaping."""
    mod = _load_ros_node(monkeypatch)
    try:
        node = mod.CommandOwner(enable_output=True, limits=(0.88, 0.88, 4.40))
        node.min_vx_active, node.min_vy_active, node.min_wz_active = 0.08, 0.35, 1.20
        node.vx_deadband, node.vy_deadband, node.wz_deadband = 0.02, 0.02, 0.05
        node.preserve_curvature = True
        node.auto_authorize_nav = True
        node.discover()
        node.on_diag(_diag("verified_pid_closed_loop"))
        node.tick()

        def shaped(vx, vy, wz):
            node.on_nav(NS(linear=NS(x=vx, y=vy, z=0.0), angular=NS(x=0.0, y=0.0, z=wz)))
            node.tick()
            return tuple(round(v, 4) for v in node.created[0].sent[-1])

        # Mostly lateral MPPI output: scale the vector until vy reaches its minimum.
        # The differential-drive rule used to give vy = 0.2 * 0.08 / 0.021 = 0.762.
        assert shaped(0.021, 0.20, 0.0) == pytest.approx((0.021 * 1.75, 0.35, 0.0), abs=1e-4)
        vx, vy, _ = shaped(0.03, 0.15, 0.10)
        assert abs(vy / vx - 5.0) < 1e-3 and vy == 0.35
        # A component already above its minimum drives the wheels: no boost.
        assert shaped(0.20, 0.10, 0.0) == (0.2, 0.1, 0.0)
        assert shaped(0.05, 0.40, 0.0) == (0.05, 0.4, 0.0)
        # Pure axes keep the established behaviour.
        assert shaped(0.0, 0.05, 0.0) == (0.0, 0.35, 0.0)
        assert shaped(0.05, 0.0, 0.2) == (0.08, 0.0, 0.32)
        assert shaped(0.05, 0.05, 0.0) == (0.08, 0.08, 0.0)
    finally:
        sys.modules.pop("dynamuhsim_control.ros_node", None)


def test_shared_control_owner_config_loads_canonical_params(monkeypatch):
    mod = _load_ros_node(monkeypatch)
    try:
        cfg = mod.load_control_owner_config()
        assert cfg["max_vx"] == 0.88
        assert cfg["max_vy"] == 0.88
        assert cfg["max_wz"] == 4.40
        assert cfg["min_vy_active"] == 0.35
        assert cfg["min_wz_active"] == 1.20
        assert cfg["traversability.caution_scale"] == 0.85
    finally:
        sys.modules.pop("dynamuhsim_control.ros_node", None)


def test_collision_checked_nav_command_is_never_boosted_or_deadbanded(monkeypatch):
    mod = _load_ros_node(monkeypatch)
    try:
        node = mod.CommandOwner(enable_output=True, limits=(0.22, 0.15, 1.5))
        node.nav_collision_checked = True
        node.auto_authorize_nav = True
        node.min_vx_active = 0.25
        node.vx_deadband = 0.04
        node.discover()
        node.on_diag(_diag("verified_pid_closed_loop"))
        node.tick()

        cmd = NS(linear=NS(x=0.038, y=0., z=0.), angular=NS(x=0., y=0., z=-0.07))
        node.on_nav(cmd)
        node.tick()
        assert node.created[0].sent[-1] == (0.038, 0., -0.07)

        cmd.linear.x, cmd.angular.z = 0.44, -0.30
        node.on_nav(cmd)
        node.tick()
        assert node.created[0].sent[-1] == (0.22, 0., -0.15)

        cmd.linear.x, cmd.angular.z = 0., 0.
        node.on_nav(cmd)
        node.tick()
        assert node.created[0].sent[-1] == (0., 0., 0.)
    finally:
        sys.modules.pop("dynamuhsim_control.ros_node", None)
