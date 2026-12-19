"""The only downstream command publisher, reused by native Website bridge.

No publisher is created unless enable_output is explicitly true. The original
Nav2 input remains /cmd_vel, requiring an explicit autonomous lease unless
auto_authorize_nav:=true is opted into by a supervised local ROS launch.
"""
import math
from pathlib import Path
import time
import uuid

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from diagnostic_msgs.msg import DiagnosticArray
from .arbiter import Arbiter, ZERO
from .traversability_safety import compatible_motion


def load_control_owner_config(config_path=None):
    """Load shared control_owner ros__parameters from dynamuhsim_navigation/config/control_owner.yaml."""
    import yaml

    candidates = []
    if config_path:
        candidates.append(Path(config_path))
    else:
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.append(Path(get_package_share_directory('dynamuhsim_navigation')) / 'config' / 'control_owner.yaml')
        except Exception:
            pass
        candidates.append(Path(__file__).resolve().parents[1] / 'config' / 'control_owner.yaml')
    for candidate in candidates:
        if candidate.is_file():
            data = yaml.safe_load(candidate.read_text(encoding='utf-8')) or {}
            params = data.get('control_owner', {}).get('ros__parameters', {})
            if isinstance(params, dict):
                return dict(params)
    return {}

try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:
    CollisionMonitorState = None


class CommandOwner(Node):
    def __init__(self, enable_output=None, limits=None, parameter_overrides=None):
        kwargs = {'parameter_overrides': parameter_overrides} if parameter_overrides is not None else {}
        super().__init__('dynamuhsim_command_owner_' + uuid.uuid4().hex[:8], **kwargs)
        self.declare_parameter('enable_output', False)
        self.declare_parameter('auto_authorize_nav', False)
        self.declare_parameter('in_topic', '/cmd_vel')
        self.declare_parameter('out_topic', '/dynamuhsim/cmd_vel')
        self.declare_parameter('diagnostics_topic', '/dynamuhsim/diagnostics')
        self.declare_parameter('collision_state_topic', '/collision_monitor_state')
        self.declare_parameter('allow_strafe', True)
        self.declare_parameter('max_vx', .10)
        self.declare_parameter('max_vy', .10)
        self.declare_parameter('max_wz', .30)
        self.declare_parameter('min_vx_active', 0.0)
        self.declare_parameter('min_vy_active', 0.0)
        self.declare_parameter('min_wz_active', 0.0)
        self.declare_parameter('vx_deadband', 0.0)
        self.declare_parameter('vy_deadband', 0.0)
        self.declare_parameter('wz_deadband', 0.0)
        self.declare_parameter('preserve_curvature', False)
        self.declare_parameter('forward_step_threshold', 0.0)
        self.declare_parameter('command_timeout_s', 0.20)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('enable_traversability_supervisor', False)
        self.declare_parameter('nav_collision_checked', False)

        enabled = bool(self.get_parameter('enable_output').value) if enable_output is None else enable_output
        limits = limits or tuple(float(self.get_parameter(n).value) for n in ('max_vx', 'max_vy', 'max_wz'))
        self.auto_authorize_nav = bool(self.get_parameter('auto_authorize_nav').value)
        self.allow_strafe = bool(self.get_parameter('allow_strafe').value)
        self.nav_collision_checked = bool(self.get_parameter('nav_collision_checked').value)
        self.min_vx_active = float(self.get_parameter('min_vx_active').value)
        self.min_vy_active = float(self.get_parameter('min_vy_active').value)
        self.min_wz_active = float(self.get_parameter('min_wz_active').value)
        self.vx_deadband = float(self.get_parameter('vx_deadband').value)
        self.vy_deadband = float(self.get_parameter('vy_deadband').value)
        self.wz_deadband = float(self.get_parameter('wz_deadband').value)
        self.preserve_curvature = bool(self.get_parameter('preserve_curvature').value)
        self.forward_step_threshold = float(self.get_parameter('forward_step_threshold').value)
        self.command_timeout_s = max(0.05, float(self.get_parameter('command_timeout_s').value))

        arbiter_timeout = min(1.0, max(0.05, self.command_timeout_s))
        self.policy = Arbiter(enabled=enabled, limits=limits, timeout=arbiter_timeout)
        self.out_topic = str(self.get_parameter('out_topic').value)
        self.in_topic = str(self.get_parameter('in_topic').value)
        self.diag_at, self.agent, self.waiting_zero = 0., False, True
        self.safety_ok = False
        self._cm_stop = False
        self._nav_raw_at = 0.0
        self.readiness_check = lambda: True
        self.qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.pub, self.sub, self.diag_sub, self.cm_sub = None, None, None, None
        self.supervisor = None
        if self.get_parameter('enable_traversability_supervisor').value:
            from .traversability_safety_ros import TraversabilitySupervisor
            self.supervisor = TraversabilitySupervisor(self, self._on_guarded_output)
        rate = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(.5, self.discover)
        self.get_logger().info('Command arbiter installed; output enabled=' + str(enabled))

    def _require_firmware_subscriber(self):
        return self.out_topic == '/dynamuhsim/cmd_vel'

    def discover(self):
        # Require actual firmware subscriber type on motor topic and refuse any other final publisher.
        subscribers = self.get_subscriptions_info_by_topic(self.out_topic)
        publishers = self.get_publishers_info_by_topic(self.out_topic)
        own = self.get_name()
        conflict = any(i.node_name != own or i.node_namespace != self.get_namespace() for i in publishers) or len(publishers) > 1
        typed = (not self._require_firmware_subscriber()) or (
            bool(subscribers) and all(i.topic_type == 'geometry_msgs/msg/Twist' for i in subscribers)
        )
        if conflict or not typed:
            self.policy.connectivity(False, conflict=conflict)
            return
        if self.policy.enabled and self.pub is None and not publishers:
            self.pub = self.create_publisher(Twist, self.out_topic, self.qos)
        subs = [
            ('sub', self.in_topic, 'geometry_msgs/msg/Twist', self.on_nav, Twist),
            ('diag_sub', str(self.get_parameter('diagnostics_topic').value), 'diagnostic_msgs/msg/DiagnosticArray', self.on_diag, DiagnosticArray),
        ]
        if CollisionMonitorState is not None:
            subs.append((
                'cm_sub',
                str(self.get_parameter('collision_state_topic').value),
                'nav2_msgs/msg/CollisionMonitorState',
                self.on_collision_state,
                CollisionMonitorState,
            ))
        for field, topic, kind, callback, cls in subs:
            infos = self.get_publishers_info_by_topic(topic)
            if infos and all(i.topic_type == kind for i in infos) and getattr(self, field) is None:
                sub_qos = 10 if cls is CollisionMonitorState else self.qos
                setattr(self, field, self.create_subscription(cls, topic, callback, sub_qos))

    def on_collision_state(self, msg):
        self._cm_stop = int(msg.action_type) in (1, 3)

    def _ensure_auto_lease(self):
        if not self.auto_authorize_nav:
            return
        with self.policy.lock:
            if not (self.policy.enabled and self.policy.ready):
                return
            # Never steal or overwrite an active manual or pending explicit autonomous lease.
            if self.policy.lease is not None:
                return
            lease = self.policy.claim('autonomous')
            self.policy.authorize_autonomous(lease)

    def on_nav(self, msg):
        if msg.linear.z != 0 or msg.angular.x != 0 or msg.angular.y != 0:
            self.policy.stop('Unsupported Nav2 axes')
            return
        if self.waiting_zero:
            self.policy.autonomous(ZERO)
            return
        if self.nav_collision_checked and not self.allow_strafe and msg.linear.y != 0.0:
            self.policy.stop('Collision-checked command includes disabled strafe')
            return
        vy = msg.linear.y if self.allow_strafe else 0.0
        cmd = (msg.linear.x, vy, msg.angular.z)
        if cmd == ZERO:
            if self.policy.source == 'autonomous' and self.policy.auto_authorized:
                self.policy.autonomous(ZERO)
            return
        self._nav_raw_at = time.monotonic()
        self._ensure_auto_lease()
        if self.nav_collision_checked and all(map(math.isfinite, cmd)):
            scale = min(1.0 / max(1.0, abs(axis) / limit) for axis, limit in zip(cmd, self.policy.limits))
            cmd = tuple(axis * scale for axis in cmd)
        self.policy.autonomous(cmd)

    def on_diag(self, msg):
        for status in msg.status:
            if status.name == 'dynamuhsim_base' and status.hardware_id == 'esp32-s3':
                values = {v.key: v.value for v in status.values}
                agent = values.get('agent_connected') == 'true'
                calibration_ok = values.get('calibration') in ('verified_open_loop', 'verified_pid_closed_loop')
                self.safety_ok = (
                    values.get('motor_enabled') == 'true'
                    and calibration_ok
                    and values.get('time_sync') == 'synced'
                    and values.get('encoder_available', '').startswith('ready')
                )
                waiting = values.get('stop_reason') == 'WAITING_ZERO_CMD'
                if not agent or waiting or agent != self.agent:
                    self.policy.connectivity(False)
                self.agent, self.waiting_zero, self.diag_at = agent, waiting, time.monotonic()

    def _boost_translation(self, vx, vy, wz):
        """Lift a too-slow mecanum translation to the motor minimum, keeping its direction.

        (vx, vy) is one translation vector. A boost is needed only when every
        nonzero component is below its own active minimum, and then the whole
        command (with wz, preserving curvature) is scaled by the smallest factor
        that brings one component to its minimum. Scaling vy by the vx factor
        alone, as for a differential drive, multiplied lateral speed several times.
        """
        if vx == 0.0 and vy == 0.0:
            return vx, vy, wz
        max_vx, max_vy, max_wz = self.policy.limits
        scales = []
        for v, minimum, limit in ((vx, self.min_vx_active, max_vx), (vy, self.min_vy_active, max_vy)):
            if v == 0.0:
                continue
            target = min(limit, minimum)
            if target <= 0.0 or abs(v) >= target:
                return vx, vy, wz  # this component already drives the wheels
            scales.append(target / abs(v))
        scale = min(scales)
        return (
            max(-max_vx, min(max_vx, vx * scale)),
            max(-max_vy, min(max_vy, vy * scale)),
            max(-max_wz, min(max_wz, wz * scale)),
        )

    def _shape_command(self, value):
        vx, vy, wz = value
        max_vx, max_vy, max_wz = self.policy.limits
        if not self.allow_strafe:
            vy = 0.0
        if self.forward_step_threshold > 0.0:
            return (max_vx if vx >= self.forward_step_threshold else 0.0, 0.0, 0.0)

        vx = 0.0 if abs(vx) < self.vx_deadband else vx
        vy = 0.0 if abs(vy) < self.vy_deadband else vy
        if not self._cm_stop:
            if self.preserve_curvature:
                vx, vy, wz = self._boost_translation(vx, vy, wz)
            else:
                if vx != 0.0 and self.min_vx_active > 0.0 and abs(vx) < self.min_vx_active:
                    vx = math.copysign(min(max_vx, self.min_vx_active), vx)
                if vx == 0.0 and vy != 0.0 and self.min_vy_active > 0.0 and abs(vy) < self.min_vy_active:
                    vy = math.copysign(min(max_vy, self.min_vy_active), vy)

            if self.min_wz_active > 0.0 and vx == 0.0 and vy == 0.0:
                min_wz = min(self.min_wz_active, 0.55) if self.policy.source == 'autonomous' else self.min_wz_active
                if wz != 0.0 and abs(wz) >= self.wz_deadband:
                    wz = math.copysign(min(max_wz, max(abs(wz), min_wz)), wz)
                else:
                    wz = 0.0
        elif vx == 0.0 and vy == 0.0 and abs(wz) < self.wz_deadband:
            wz = 0.0
        return (vx, vy, wz)

    def _output_readiness(self):
        publishers = self.get_publishers_info_by_topic(self.out_topic)
        conflict = any(p.node_name != self.get_name() or p.node_namespace != self.get_namespace() for p in publishers) or len(publishers) > 1
        typed = self.get_subscriptions_info_by_topic(self.out_topic)
        if self._require_firmware_subscriber():
            ready = bool(self.pub and typed) and all(p.topic_type == 'geometry_msgs/msg/Twist' for p in typed)
            ready = ready and self.agent and time.monotonic() - self.diag_at < 2.5 and not self.waiting_zero and self.safety_ok and self.readiness_check()
        else:
            ready = bool(self.pub) and self.readiness_check()
        return ready, conflict

    def _publish_velocity(self, velocity):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = velocity
        self.pub.publish(msg)

    def _on_guarded_output(self, request, velocity):
        ready, conflict = self._output_readiness()
        with self.policy.lock:
            self.policy.connectivity(ready, conflict=conflict)
            if self.pub is None or conflict:
                return False
            current = self.policy.output()
            shaped = self._shape_command(current)
            if (
                not ready or current == ZERO or self.policy.generation != request.generation
                or not (shaped == request.original or compatible_motion(shaped, velocity))
            ):
                self._publish_velocity(ZERO)
                return False
            self._publish_velocity(velocity)
            return True

    def tick(self):
        # Check exclusivity on every output, never revive a lease after a graph fault.
        ready, conflict = self._output_readiness()
        with self.policy.lock:
            self.policy.connectivity(ready, conflict=conflict)
            if (
                self.auto_authorize_nav
                and ready
                and self.policy.source == 'autonomous'
                and self._nav_raw_at > 0.0
                and (time.monotonic() - self._nav_raw_at) <= self.command_timeout_s
            ):
                now = self.policy.clock()
                self.policy.deadline = max(self.policy.deadline, now + self.policy.timeout)
                if self.policy.input_at is not None:
                    self.policy.input_at = max(self.policy.input_at, now)
            value = self.policy.output()
            shaped = ZERO
            if ready:
                if self.nav_collision_checked and self.policy.source == 'autonomous':
                    # An upstream monitor already approved this velocity. Boosting here
                    # could drive farther into the collision zone than it evaluated.
                    shaped = value
                else:
                    shaped = self._shape_command(value)
            gen = self.policy.generation
        if self.supervisor is not None:
            waiting = self.supervisor.submit(shaped, gen, ready and not conflict)
            with self.policy.lock:
                if self.pub is not None and not conflict and self.policy.generation == gen:
                    if not waiting:
                        self._publish_velocity(ZERO)
                    elif self.supervisor.last_accepted is not None:
                        self._publish_velocity(self.supervisor.last_accepted[2])
            return
        with self.policy.lock:
            if self.pub is None or conflict or self.policy.generation != gen:
                return
            # Zero preserves the firmware WAITING_ZERO_CMD unlock without granting a lease.
            self._publish_velocity(shaped)

    def close(self):
        self.policy.stop('Bridge shutdown')
        if self.pub:
            publishers = self.get_publishers_info_by_topic(self.out_topic)
            if len(publishers) == 1 and publishers[0].node_name == self.get_name():
                self.pub.publish(Twist())
