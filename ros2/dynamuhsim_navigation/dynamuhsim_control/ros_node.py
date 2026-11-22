"""The only downstream command publisher, reused by native Website bridge.

No publisher is created unless enable_output is explicitly true. The original
Nav2 input remains /cmd_vel, but it requires an explicit autonomous lease.
"""
import time
import uuid

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from diagnostic_msgs.msg import DiagnosticArray
from .arbiter import Arbiter, ZERO


class CommandOwner(Node):
    def __init__(self, enable_output=None, limits=None):
        super().__init__('dynamuhsim_command_owner_' + uuid.uuid4().hex[:8])
        self.declare_parameter('enable_output', False)
        self.declare_parameter('in_topic', '/cmd_vel')
        self.declare_parameter('out_topic', '/dynamuhsim/cmd_vel')
        self.declare_parameter('diagnostics_topic', '/dynamuhsim/diagnostics')
        self.declare_parameter('allow_strafe', True)
        self.declare_parameter('max_vx', .10)
        self.declare_parameter('max_vy', .10)
        self.declare_parameter('max_wz', .30)
        enabled = bool(self.get_parameter('enable_output').value) if enable_output is None else enable_output
        limits = limits or tuple(float(self.get_parameter(n).value) for n in ('max_vx', 'max_vy', 'max_wz'))
        self.policy = Arbiter(enabled=enabled, limits=limits)
        self.out_topic = str(self.get_parameter('out_topic').value)
        self.in_topic = str(self.get_parameter('in_topic').value)
        self.diag_at, self.agent, self.waiting_zero = 0., False, True
        self.safety_ok = False
        self.readiness_check = lambda: True
        self.qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.pub, self.sub, self.diag_sub = None, None, None
        self.create_timer(.05, self.tick)
        self.create_timer(.5, self.discover)
        self.get_logger().info('Command arbiter installed; output enabled=' + str(enabled))

    def discover(self):
        # Require actual firmware subscriber type and refuse any other final publisher.
        subscribers = self.get_subscriptions_info_by_topic(self.out_topic)
        publishers = self.get_publishers_info_by_topic(self.out_topic)
        own = self.get_name()
        conflict = any(i.node_name != own or i.node_namespace != self.get_namespace() for i in publishers) or len(publishers) > 1
        typed = bool(subscribers) and all(i.topic_type == 'geometry_msgs/msg/Twist' for i in subscribers)
        if conflict or not typed:
            self.policy.connectivity(False, conflict=conflict)
            return
        if self.policy.enabled and self.pub is None and not publishers:
            self.pub = self.create_publisher(Twist, self.out_topic, self.qos)
        for field, topic, kind, callback, cls in (
            ('sub', self.in_topic, 'geometry_msgs/msg/Twist', self.on_nav, Twist),
            ('diag_sub', str(self.get_parameter('diagnostics_topic').value), 'diagnostic_msgs/msg/DiagnosticArray', self.on_diag, DiagnosticArray),
        ):
            infos = self.get_publishers_info_by_topic(topic)
            if infos and all(i.topic_type == kind for i in infos) and getattr(self, field) is None:
                setattr(self, field, self.create_subscription(cls, topic, callback, self.qos))

    def on_nav(self, msg):
        if msg.linear.z != 0 or msg.angular.x != 0 or msg.angular.y != 0:
            self.policy.stop('Unsupported Nav2 axes')
            return
        vy = msg.linear.y if self.get_parameter('allow_strafe').value else 0.
        self.policy.autonomous((msg.linear.x, vy, msg.angular.z))

    def on_diag(self, msg):
        for status in msg.status:
            if status.name == 'dynamuhsim_base' and status.hardware_id == 'esp32-s3':
                values = {v.key: v.value for v in status.values}
                agent = values.get('agent_connected') == 'true'
                self.safety_ok = values.get('motor_enabled') == 'true' and values.get('calibration') == 'verified_open_loop' and values.get('time_sync') == 'synced' and values.get('encoder_available','').startswith('ready')
                waiting = values.get('stop_reason') == 'WAITING_ZERO_CMD'
                if not agent or waiting or agent != self.agent:
                    self.policy.connectivity(False)
                self.agent, self.waiting_zero, self.diag_at = agent, waiting, time.monotonic()

    def tick(self):
        # Check exclusivity on every output, never revive a lease after a graph fault.
        publishers = self.get_publishers_info_by_topic(self.out_topic)
        conflict = any(p.node_name != self.get_name() or p.node_namespace != self.get_namespace() for p in publishers) or len(publishers) > 1
        typed = self.get_subscriptions_info_by_topic(self.out_topic)
        ready = bool(self.pub and typed) and all(p.topic_type == 'geometry_msgs/msg/Twist' for p in typed)
        ready = ready and self.agent and time.monotonic()-self.diag_at < 2.5 and not self.waiting_zero and self.safety_ok and self.readiness_check()
        with self.policy.lock:
            self.policy.connectivity(ready, conflict=conflict)
            value = self.policy.output()
            if self.pub is None or conflict:
                return
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = value if ready else ZERO
            # Zero preserves the firmware WAITING_ZERO_CMD unlock without granting a lease.
            self.pub.publish(msg)

    def close(self):
        self.policy.stop('Bridge shutdown')
        if self.pub:
            publishers = self.get_publishers_info_by_topic(self.out_topic)
            if len(publishers) == 1 and publishers[0].node_name == self.get_name():
                self.pub.publish(Twist())
