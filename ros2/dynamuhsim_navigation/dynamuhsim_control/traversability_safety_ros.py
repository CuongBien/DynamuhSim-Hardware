"""ROS observations and the stamped Collision Monitor round trip."""

from collections import deque
from dataclasses import dataclass
from math import atan2, hypot, isfinite, pi, remainder
from time import monotonic

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .arbiter import ZERO
from .traversability_safety import (
    GroundGrid, GroundMemory, Pose, TraversabilityPolicy,
    clamp_collision_reply, compatible_motion, safe_collision_reply, valid_odom_covariance,
)


def _stamp(message):
    stamp = message.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec


def _age(now, stamp):
    return (now - stamp) * 1e-9


def _fresh(now, stamp, timeout):
    return stamp > 0 and 0. <= _age(now, stamp) <= timeout


def _pose(message):
    p, q = message.position, message.orientation
    if not all(isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
        raise ValueError("Invalid position or orientation")
    if abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.) > 1e-3:
        raise ValueError("Invalid quaternion")
    return Pose(p.x, p.y, atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def _axes(message):
    if (message.linear.z, message.angular.x, message.angular.y) != ZERO:
        raise ValueError("Unsupported velocity axes")
    velocity = message.linear.x, message.linear.y, message.angular.z
    if not all(isfinite(value) for value in velocity):
        raise ValueError("Non-finite velocity")
    return velocity


@dataclass(frozen=True)
class Odom:
    stamp: int
    received: float
    pose: Pose
    velocity: tuple


@dataclass(frozen=True)
class Observation:
    stamp: int
    received: float
    grid: GroundGrid


@dataclass(frozen=True)
class Request:
    stamp: int
    sent: float
    original: tuple
    limited: tuple
    generation: int


class TraversabilitySupervisor:
    def __init__(self, node, on_output):
        self.node = node
        self.on_output = on_output

        def param(name, default):
            return node.declare_parameter("traversability." + name, default).value

        footprint = param("footprint", [0.1375, 0.120, 0.1375, -0.120, -0.1375, -0.120, -0.1375, 0.120])
        if not 6 <= len(footprint) <= 24 or len(footprint) % 2 or not all(
            isfinite(coordinate) and abs(coordinate) <= 1. for coordinate in footprint
        ):
            raise ValueError("Expected a planar footprint as an array of x/y pairs")
        self.policy = TraversabilityPolicy(
            list(zip(footprint[::2], footprint[1::2])), param("horizon", 0.8),
            param("strict", True), param("caution_scale", 0.25),
        )
        self.require_observed_floor = param("require_observed_floor", False)
        self.odom_timeout = param("odom_timeout", 0.45)
        self.ground_timeout = param("ground_timeout", 0.9)
        self.scan_timeout = param("scan_timeout", 0.8)
        self.health_timeout = param("health_timeout", 1.5)
        self.hazard_timeout = param("hazard_timeout", 1.2)
        self.floor_memory_timeout = param("floor_memory_timeout", 2.5)
        self.monitor_timeout = param("monitor_timeout", 0.35)
        if not (
            0.05 <= self.odom_timeout <= 0.5 and 0.1 <= self.ground_timeout <= 1.0
            and 0.1 <= self.scan_timeout <= 1.0 and self.ground_timeout <= self.hazard_timeout <= 2.0
            and 0.2 <= self.health_timeout <= 3.0 and 0.05 <= self.monitor_timeout <= 0.50
            and 0.6 <= self.floor_memory_timeout <= 10.0
        ):
            raise ValueError("Invalid traversability watchdog settings")
        self.ground_memory = GroundMemory()
        self._composed_cache = None
        self.base = param("base_frame", "base_footprint")
        self.odom_frame = param("odom_frame", "odom")
        self.pre_topic = node.resolve_topic_name(param("monitor_input", "/traversability/velocity_limit"))
        self.post_topic = node.resolve_topic_name(param("monitor_output", "/traversability/collision_checked"))
        self.monitor = param("monitor_name", "collision_monitor")
        names = (self.pre_topic, self.post_topic,
                 node.resolve_topic_name(node.in_topic), node.resolve_topic_name(node.out_topic))
        if len(set(names)) != len(names):
            raise ValueError("Traversability chain requires separate velocity topics")
        self.pre_pub = node.create_publisher(TwistStamped, self.pre_topic, 1)
        self.diag_pub = node.create_publisher(DiagnosticArray, "/traversability/safety_diagnostics", 5)
        self.odom = deque(maxlen=128)
        self.ground = None
        self.recent_hazards = deque(maxlen=32)
        self.pending_grids = {}
        self.health = None
        self.ground_mode = "UNAVAILABLE"
        self.scan = None
        self.pending = {}
        self.last_request = None
        self.last_stamp = 0
        self.last_accepted = None
        self.last_status = None
        self.next_diagnostic = 0.
        self.subscriptions = [
            node.create_subscription(
                Odometry, param("odom_topic", "/odom"), self.on_odom, qos_profile_sensor_data,
            ),
            node.create_subscription(
                DiagnosticArray, param("health_topic", "/diagnostics"), self.on_health, qos_profile_sensor_data,
            ),
            node.create_subscription(
                LaserScan, param("scan_topic", "/scan"), self.on_scan, qos_profile_sensor_data,
            ),
            node.create_subscription(
                OccupancyGrid, param("grid_topic", "/traversability/local_grid"),
                lambda msg: self.on_grid(msg, 0), qos_profile_sensor_data,
            ),
            node.create_subscription(
                OccupancyGrid, param("edge_topic", "/traversability/edge_evidence"),
                lambda msg: self.on_grid(msg, 1), qos_profile_sensor_data,
            ),
            node.create_subscription(TwistStamped, self.post_topic, self.on_reply, qos_profile_sensor_data),
        ]

    def _now(self):
        return self.node.get_clock().now().nanoseconds

    def _clear_odometry(self):
        self.odom.clear()
        self.pending_grids.clear()
        self.recent_hazards.clear()
        self.ground = None
        self.ground_memory.clear()
        self._composed_cache = None

    def on_odom(self, message):
        now, stamp = self._now(), _stamp(message)
        if not _fresh(now, stamp, self.odom_timeout) or (self.odom and stamp <= self.odom[-1].stamp <= now):
            return
        velocity = message.twist.twist
        if (
            message.header.frame_id != self.odom_frame or message.child_frame_id != self.base
            or not valid_odom_covariance(message.pose.covariance, message.twist.covariance)
        ):
            self._clear_odometry()
            return
        try:
            pose = _pose(message.pose.pose)
            twist = velocity.linear.x, velocity.linear.y, velocity.angular.z
            if not all(isfinite(value) for value in twist) or hypot(*twist[:2]) > 1.5 or abs(twist[2]) > 6.0:
                raise ValueError("Invalid odometry twist")
        except ValueError:
            self._clear_odometry()
            return
        if self.odom:
            previous = self.odom[-1]
            dt = _age(stamp, previous.stamp)
            p = previous.pose
            if (
                not 0. < dt <= self.odom_timeout or hypot(pose.x - p.x, pose.y - p.y) > 0.15 + 1.5 * dt
                or abs(remainder(pose.yaw - p.yaw, 2 * pi)) > 0.25 + 6.0 * dt
            ):
                self._clear_odometry()
        self.odom.append(Odom(stamp, monotonic(), pose, twist))
        self._resolve_grids(now)

    def _pose_at(self, stamp):
        for i, after in enumerate(self.odom):
            if after.stamp == stamp:
                return after.pose
            if after.stamp > stamp and i > 0:
                before = self.odom[i - 1]
                a, b = before.pose, after.pose
                f = (stamp - before.stamp) / (after.stamp - before.stamp)
                return Pose(a.x + f * (b.x - a.x), a.y + f * (b.y - a.y),
                            a.yaw + f * remainder(b.yaw - a.yaw, 2 * pi))
        return None

    def on_health(self, message):
        stamp = _stamp(message)
        if not _fresh(self._now(), stamp, self.health_timeout):
            return
        for status in message.status:
            if status.name == "rgbd_obstacle_cloud_node: Perception Health" and status.hardware_id == "realsense_d435i":
                if self.health is None or stamp > self.health[0]:
                    values = {kv.key: kv.value for kv in status.values}
                    self.health = stamp, monotonic(), values.get("state") == "HEALTHY"
                    self.ground_mode = values.get("ground_mode", "UNAVAILABLE")
                return

    def on_scan(self, message):
        stamp = _stamp(message)
        if _fresh(self._now(), stamp, self.scan_timeout) and (self.scan is None or stamp > self.scan[0]):
            valid = bool(message.header.frame_id) and any(
                isfinite(value) and message.range_min <= value <= message.range_max
                for value in message.ranges
            )
            self.scan = stamp, monotonic(), valid

    def on_grid(self, message, channel):
        now, stamp = self._now(), _stamp(message)
        if not _fresh(now, stamp, self.ground_timeout):
            return
        if stamp not in self.pending_grids and len(self.pending_grids) >= 12:
            del self.pending_grids[min(self.pending_grids)]
        pair = self.pending_grids.setdefault(stamp, [None, None])
        pair[channel] = message, monotonic()
        self._resolve_grids(now)

    def _resolve_grids(self, now):
        if not self.odom:
            return
        for stamp, pair in sorted(self.pending_grids.items()):
            if (
                stamp < self.odom[0].stamp or not _fresh(now, stamp, self.ground_timeout)
                or (self.ground is not None and stamp <= self.ground.stamp)
            ):
                del self.pending_grids[stamp]
                continue
            if stamp > self.odom[-1].stamp or any(entry is None for entry in pair):
                continue
            del self.pending_grids[stamp]
            (grid, arrived), (edges, edge_arrived) = pair
            try:
                observation = self._decode(grid, edges, self._pose_at(stamp), stamp, min(arrived, edge_arrived))
            except ValueError:
                self.ground = None
                continue
            if self.ground and self.ground.grid.hazards:
                self.recent_hazards.append(self.ground)
            self.ground = observation
            self.ground_memory.update(observation.grid, observation.received, self.floor_memory_timeout)
            self._composed_cache = None

    def _decode(self, grid, edges, robot, stamp, arrived):
        info, other = grid.info, edges.info
        count = info.width * info.height
        if (
            robot is None or grid.header.frame_id != self.base or edges.header.frame_id != self.base
            or not 0.02 - 1e-9 <= info.resolution <= 0.25 or not 0 < count <= 40000
            or info.width != other.width or info.height != other.height or info.origin != other.origin
            or info.resolution != other.resolution or len(grid.data) != count or len(edges.data) != count
        ):
            raise ValueError("Invalid paired ground grid")
        origin = _pose(info.origin)
        q = info.origin.orientation
        if abs(q.x) > 1e-6 or abs(q.y) > 1e-6 or hypot(origin.x, origin.y) > 10.:
            raise ValueError("Ground grid origin is unsupported")
        hazards = set()
        for i, (cell, edge) in enumerate(zip(grid.data, edges.data)):
            if cell not in (-1, 0, 100) or edge not in (-1, 0, 100) or (edge == 100 and cell != 100):
                raise ValueError("Invalid traversability labels")
            if cell == 100:
                hazards.add(i)
        ground = GroundGrid(robot.compose(origin), info.resolution, info.width, info.height,
                            tuple(grid.data), frozenset(hazards))
        return Observation(stamp, arrived, ground)

    def evaluate(self, velocity):
        now, steady = self._now(), monotonic()
        if not self.odom:
            return "ODOMETRY_LOST", ZERO
        odom = self.odom[-1]
        if not _fresh(now, odom.stamp, self.odom_timeout) or steady - odom.received > self.odom_timeout:
            return "ODOMETRY_LOST", ZERO
        ground = self.ground
        if (
            ground is None or not _fresh(now, ground.stamp, self.ground_timeout)
            or steady - ground.received > self.ground_timeout or self.health is None or self.scan is None
        ):
            return "SENSOR_LOST", ZERO
        stamp, received, healthy = self.health
        if not healthy or not _fresh(now, stamp, self.health_timeout) or steady - received > self.health_timeout:
            return "SENSOR_LOST", ZERO
        if self.require_observed_floor and 0 not in ground.grid.cells:
            return "SENSOR_LOST", ZERO
        stamp, received, valid = self.scan
        if not valid or not _fresh(now, stamp, self.scan_timeout) or steady - received > self.scan_timeout:
            return "SENSOR_LOST", ZERO
        retained = [
            entry.grid for entry in self.recent_hazards
            if _fresh(now, entry.stamp, self.hazard_timeout) and steady - entry.received <= self.hazard_timeout
        ]
        measured = (
            ZERO if hypot(odom.velocity[0], odom.velocity[1]) < 0.015 and abs(odom.velocity[2]) < 0.02
            else odom.velocity
        )
        cache_key = (
            ground.stamp, len(retained),
            int(odom.pose.x * 50), int(odom.pose.y * 50), int(odom.pose.yaw * 20),
        )
        if self._composed_cache is not None and self._composed_cache[0] == cache_key:
            composed = self._composed_cache[1]
        else:
            composed = self.ground_memory.compose(
                odom.pose, ground.grid, tuple(retained), steady, self.floor_memory_timeout,
            )
            self._composed_cache = (cache_key, composed)
        return self.policy.evaluate(
            velocity, (odom.pose, measured), composed, (ground.grid, *retained), _age(now, odom.stamp),
        )

    def _monitor_ready(self):
        pre = self.node.get_publishers_info_by_topic(self.pre_topic)
        post = self.node.get_publishers_info_by_topic(self.post_topic)
        namespace = self.node.get_namespace()
        return (
            [(p.node_namespace, p.node_name, p.topic_type) for p in pre]
            == [(namespace, self.node.get_name(), "geometry_msgs/msg/TwistStamped")]
            and [(p.node_namespace, p.node_name, p.topic_type) for p in post]
            == [(namespace, self.monitor, "geometry_msgs/msg/TwistStamped")]
        )

    def _diagnostic(self, state, monitor, requested, limited):
        at = monotonic()
        blocked = requested != ZERO and limited == ZERO
        status_key = (state, monitor, self.ground_mode, blocked)
        if status_key == self.last_status and at < self.next_diagnostic:
            return
        self.last_status = status_key
        self.next_diagnostic = at + 0.5
        if blocked:
            self.node.get_logger().warning(
                f"Traversability stopped motion: {state}, depth ground mode: {self.ground_mode}",
                throttle_duration_sec=3.0,
            )
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        status = DiagnosticStatus(name="traversability_safety", hardware_id="dynamuhsim_base",
                                  message=state)
        status.level = (
            DiagnosticStatus.ERROR if state in ("SENSOR_LOST", "ODOMETRY_LOST")
            else DiagnosticStatus.WARN if state != "SAFE" or monitor == "unavailable"
            else DiagnosticStatus.OK
        )
        status.values = [KeyValue(key="state", value=state), KeyValue(key="collision_monitor", value=monitor),
                         KeyValue(key="ground_mode", value=self.ground_mode)]
        status.values.extend(KeyValue(key=axis, value=str(value))
                             for axis, value in zip(("vx_requested", "vy_requested", "wz_requested"), requested))
        status.values.extend(KeyValue(key=axis, value=str(value))
                             for axis, value in zip(("vx_limit", "vy_limit", "wz_limit"), limited))
        msg.status = [status]
        self.diag_pub.publish(msg)

    def submit(self, velocity, generation, armed):
        """Return whether the previously checked output may wait for a new reply."""
        state, limited = self.evaluate(velocity)
        now, steady = self._now(), monotonic()
        self.pending = {
            stamp: req for stamp, req in self.pending.items()
            if steady - req.sent <= self.monitor_timeout
        }
        ready = armed and self._monitor_ready() and now > self.last_stamp
        recent_reply = self.last_accepted is not None and steady - self.last_accepted[1] <= self.monitor_timeout
        if not armed:
            monitor = "disarmed"
        elif not ready:
            monitor = "unavailable"
        elif limited != ZERO and not recent_reply:
            monitor = "waiting_for_reply"
        else:
            monitor = "ready"
        self._diagnostic(state, monitor, velocity, limited)
        if not ready or limited == ZERO:
            self.pending.clear()
            self.last_request = None
            self.last_accepted = None
            return False
        refresh_s = min(0.08, self.monitor_timeout * 0.25)
        inflight = self.last_request
        same_inflight = (
            inflight is not None
            and inflight.stamp in self.pending
            and inflight.generation == generation
            and inflight.original == velocity
            and inflight.limited == limited
            and steady - inflight.sent < refresh_s
        )
        if not same_inflight:
            command = TwistStamped()
            command.header.stamp.sec, command.header.stamp.nanosec = divmod(now, 10**9)
            command.header.frame_id = self.base
            command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = limited
            self.last_stamp = now
            req = Request(now, steady, velocity, limited, generation)
            self.pending[now] = req
            self.last_request = req
            self.pre_pub.publish(command)
        if (
            recent_reply and self.last_accepted[0] == generation
            and safe_collision_reply(self.last_accepted[2], limited)
            and not safe_collision_reply(limited, self.last_accepted[2])
        ):
            self.last_accepted = (generation, self.last_accepted[1], limited)
        return (
            recent_reply and self.last_accepted[0] == generation
            and (
                safe_collision_reply(limited, self.last_accepted[2])
                or compatible_motion(limited, self.last_accepted[2])
            )
        )

    def on_reply(self, response):
        stamp = _stamp(response)
        request = self.pending.pop(stamp, None)
        if request is None:
            return
        self.pending = {k: v for k, v in self.pending.items() if k >= stamp}
        valid = (
            response.header.frame_id == self.base and self._monitor_ready()
            and monotonic() - request.sent <= self.monitor_timeout
            and _fresh(self._now(), request.stamp, self.monitor_timeout)
        )
        output = ZERO
        if valid:
            try:
                reply = _axes(response.twist)
                _, current_limit = self.evaluate(request.original)
                if safe_collision_reply(request.limited, reply):
                    output = clamp_collision_reply(current_limit, reply)
            except ValueError:
                pass
        forwarded = self.on_output(request, output)
        self.last_accepted = (request.generation, monotonic(), output) if valid and forwarded else None
