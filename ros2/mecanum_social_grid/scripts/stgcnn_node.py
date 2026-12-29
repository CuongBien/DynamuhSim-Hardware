"""Forecast YOLO RGB-D people or explicitly selected geometric tracks in odom. This node publishes no velocity or motor commands."""

import json
import math
import resource
import signal
import sys
from array import array
from collections import deque
from time import perf_counter

import numpy as np
import rclpy
from markers import markers
from memory import Memory
from movers import Movers
from mecanum_social_grid.msg import SocialDecision, TimedGrid, TrackForecast
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Header, String
from ros_predictor import configured_predictor, load_predictor
from stgcnn_core import (
    DUAL,
    ETH,
    JointPredictor,
    STILL_SIGMA,
    TRACK_SIGMA,
    MAX_AGE_NS,
    RADIUS,
    RESOLUTION,
    SAMPLES,
    SIZE,
    STEP_NS,
    preview_slice,
    forecast,
)
from tf2_ros import Buffer, TransformException, TransformListener
from tracking import FusedHistories, FusedPerson, Tracker, camera_noise, recent_motion
from visualization_msgs.msg import MarkerArray


def grid_message(header, origin, data, step_ns):
    return TimedGrid(
        header=header,
        step_ns=step_ns,
        origin_x=float(origin[0]),
        origin_y=float(origin[1]),
        resolution=RESOLUTION,
        width=SIZE,
        height=SIZE,
        cost_scale=1.0,
        data=array("B", data.tobytes()),
    )


def predictive_tracks(ready, warm, starts, paths):
    """Pair fully observed tracks, then new people with a reliable velocity, with their rasterized paths.

    paths is the output of forecast(). Held new people stay on the grid only.
    """
    rows = [(key, path, *recent_motion(history))
            for (key, history), path in zip(ready.items(), paths[len(warm):], strict=True)]
    rows += [(key, path, starts[key], False) for key, path in zip(warm, paths) if key in starts]
    forecasts = []
    for key, path, velocity, turning in rows:
        forecasts.append(TrackForecast(
            id=int(key), x=path[:, 0].tolist(), y=path[:, 1].tolist(),
            vx=float(velocity[0]), vy=float(velocity[1]), turning=turning,
        ))
    return forecasts


def check_planning(planning, mode, profile):
    """The planners need MPPI and a model with the step and point count that they read."""
    if planning not in ("grid", "predictive"):
        raise ValueError("social_planning must be grid or predictive")
    if planning == "predictive" and not (mode == "mppi" and profile.predictive):
        raise ValueError(f"predictive requires MPPI and 8 -> 12 points at 100 ms. {profile.name} has "
                         f"{profile.observed} -> {profile.predicted} points at {profile.history_ns // 10**6} ms")


def check_measurements(stateful, source, fused_ids):
    """A filter must not be updated with positions that the fusion extrapolated to the message time."""
    if stateful is True and source == "fused" and not fused_ids:
        raise ValueError("social_profile:=imm needs social_fused_ids:=true: E0 reports extrapolated positions "
                         "as measurements")


def new_tracker(profile, source, fused_ids):
    """fused_ids keeps the fusion's IDs and measurement times. dual without it tracks exactly as V4 at 9a2e09c."""
    if source == "fused" and fused_ids:
        return FusedHistories(profile.history_ns)
    original = profile is DUAL and not fused_ids
    return Tracker(profile.history_ns, camera_noise if source == "yolo_rgbd" and not original else None)


PLANES = slice(0, 25, 2)  # the grid uses every second 100 ms sample, 0..2.4 s


def dual_message(key, velocity, turning, mean, cov, scenarios=None):
    """The V4 planner reads mean and covariance over 4.8 s, and joint scenarios if the profile has them.

    x and y keep the first 1.2 s for V3.
    """
    joint = {} if scenarios is None else {
        name: array("f", scenarios[..., i].astype(np.float32).tobytes()) for i, name in enumerate(("scenario_x", "scenario_y"))}
    return TrackForecast(
        id=int(key), x=mean[:13, 0].tolist(), y=mean[:13, 1].tolist(),
        vx=float(velocity[0]), vy=float(velocity[1]), turning=turning,
        mean_x=mean[:, 0].tolist(), mean_y=mean[:, 1].tolist(),
        cov_xx=cov[:, 0, 0].tolist(), cov_xy=cov[:, 0, 1].tolist(), cov_yy=cov[:, 1, 1].tolist(),
        standing=bool(np.linalg.norm(velocity) < 0.15), **joint,
    )


def new_people(predict, warm, starts, spreads):
    """V4+: mean and covariance over 4.8 s of people without a history, from the velocity of the fusion.

    The mean is a straight line. The covariance is the one V4 gives to somebody seen walking on that line,
    plus the uncertainty of the fusion's position and velocity, so it is never below V4's own.
    They get their own network call: people with a history keep the forecast they have without them.
    """
    keys = [key for key in warm if key in starts and spreads.get(key) is not None]
    if not keys:
        return {}
    xy, v = np.array([warm[k] for k in keys]), np.array([starts[k] for k in keys])
    past = np.arange(-7, 1)[None, :, None] * 1e-9
    walked = [xy[:, None] + v[:, None] * past * step for step in (DUAL.history_ns, ETH.step_ns)]
    _, cov, _ = predict(*walked, v, np.zeros(len(keys), bool))
    line = xy[:, None] + v[:, None] * (np.arange(SAMPLES) * 0.1)[None, :, None]
    return {key: (line[i], cov[i] + spreads[key]) for i, key in enumerate(keys)}


def dual_forecast(predict, tracker, stamp, ready, warm, starts=None, spreads=None):
    """Join both checkpoints. Return grid paths and covariances, dashboard rows and messages.

    starts and spreads hold the velocity and FusedPerson.spread() of new people. Without them this is V4:
    new people stay where they are, on the grid only.
    """
    t = np.arange(0, 25, 2) * 0.1
    still = np.interp(t, np.arange(13) * 0.4, np.r_[0.0, predict.blend.still if getattr(predict, "blend", None) else STILL_SIGMA])
    waiting = ((still**2) + TRACK_SIGMA**2)[:, None, None] * np.eye(2)
    fresh = new_people(predict, warm, starts or {}, spreads or {})
    paths = [fresh[key][0][PLANES] if key in fresh else np.tile(xy, (13, 1)) for key, xy in warm.items()]
    covs = [fresh[key][1][PLANES] if key in fresh else waiting for key in warm]
    joint = isinstance(predict, JointPredictor)
    newcomers = [dual_message(key, starts[key], False, *fresh[key], predict.straight(key, *fresh[key]) if joint else None)
                 for key in fresh]
    if not ready:
        return paths, covs, [], newcomers
    motion = [recent_motion(h) for h in ready.values()]
    long = [tracker.long_history(key, stamp, h[-1], ETH.step_ns) for key, h in ready.items()]
    mean, cov, held = predict(list(ready.values()), long, [m[0] for m in motion], [m[1] for m in motion],
                              **({"keys": list(ready)} if joint else {}))
    rows, messages = [], []
    for i, (key, h) in enumerate(ready.items()):
        velocity, turning = motion[i]
        paths.append(mean[i, PLANES])
        covs.append(cov[i, PLANES])
        rows.append({"id": key, "xy": h[-1].tolist(), "held": bool(held[i]),
                     "forecast_source": "hold" if held[i] else "model", "history": h.tolist(),
                     "nn": mean[i, 2:25:2].tolist(), "far": mean[i, 24::4].tolist(),
                     "cov": cov[i, 2:25:2].tolist()})
        messages.append(dual_message(key, velocity, turning, mean[i], cov[i], predict.scenarios[:, i] if joint else None))
    return paths, covs, rows, messages + newcomers


def remembered(kept):
    """Grid paths and covariances, dashboard rows and messages of people out of sight, as dual_forecast() gives them."""
    paths, covs, rows, messages = [], [], [], []
    for key, now in kept.items():
        velocity = (now.mean[5] - now.mean[0]) / 0.5
        paths.append(now.mean[PLANES])
        covs.append(now.cov[PLANES])
        rows.append({"id": key, "xy": now.mean[0].tolist(), "path": now.mean[2:25:2].tolist()})
        messages.append(dual_message(key, velocity, False, now.mean, now.cov, now.scenarios))
    return paths, covs, rows, messages


def pose(tf):
    from depth_geometry import transform

    p, q = tf.translation, tf.rotation
    return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


DEPTH_TOPIC = "camera/camera/depth/image_rect_raw"
HUMAN_TOPIC = "/perception/human_detections"
FUSED_TOPIC = "/perception/fused_objects"


def fused_points(msg, walkers=()):
    """Confirmed/coasted fused people (CLASS_PERSON with live semantic confidence) in odom, as FusedPerson.

    walkers: IDs that count as people without a name from YOLO, see movers.py.
    """
    if msg.header.frame_id != "odom":
        raise ValueError("Expected fused objects in odom")
    people = []
    for obj in msg.objects:
        # TRACKING_TENTATIVE=0; CLASS_PERSON=1
        if obj.tracking_state == 0:
            continue
        if (obj.class_id != 1 or obj.semantic_confidence < 0.25) and obj.id not in walkers:
            continue
        p, v = obj.position, obj.velocity
        if all(map(math.isfinite, (p.x, p.y))):
            people.append(FusedPerson(
                id=int(obj.id), xy=(p.x, p.y), velocity=(v.x, v.y),
                covariance=tuple(obj.covariance), tracking_state=int(obj.tracking_state),
                # A negative age means this sensor never measured the person.
                lidar_stamp=Time.from_msg(obj.last_lidar_stamp).nanoseconds if obj.lidar_age_s >= 0 else None,
                camera_stamp=Time.from_msg(obj.last_camera_stamp).nanoseconds if obj.camera_age_s >= 0 else None,
            ))
    return people


def human_points(msg):
    """Only metric, depth-supported person detections at this exposure belong to the tracker."""
    if msg.header.frame_id != "odom":
        raise ValueError("Expected human detections in odom")
    points = []
    for det in msg.detections:
        p = det.position_odom
        if (det.class_id == 0 and det.class_name == "person" and det.has_odom_pose
                and 0.0 < det.confidence <= 1.0 and det.valid_depth_samples > 0
                and 0.25 <= det.depth_m <= 8.0
                and all(map(math.isfinite, (p.x, p.y, p.z)))):
            points.append((p.x, p.y))
    if msg.detections and not points:
        raise ValueError("No valid RGB-D person poses. Check aligned depth and camera -> odom TF.")
    return points


class SocialForecast(Node):
    def __init__(self):
        super().__init__("social_stgcnn")
        self.predict = configured_predictor(self)
        self.profile = self.predict.profile
        self.mode = self.declare_parameter("social_mode", "shadow").value
        self.planning = self.declare_parameter("social_planning", "grid").value
        check_planning(self.planning, self.mode, self.profile)
        self.decision = None
        if self.planning == "predictive":
            self.create_subscription(SocialDecision, "/social/decision", self.on_decision, 1)
        self.source = self.declare_parameter("social_source", "yolo_rgbd").value
        if self.source not in ("yolo_rgbd", "fused", "depth"):
            raise ValueError("social_source must be yolo_rgbd, fused or depth")
        # Ablation E0 and V4: false re-associates fused positions and trusts them as measurements, as in 1678a65.
        self.fused_ids = self.declare_parameter("social_fused_ids", True).value
        check_measurements(self.predict.stateful, self.source, self.fused_ids)
        # Ablation E2 and V4+: forecast new fused people by velocity while their history is still too short.
        # Default limit: 1.2 s x 0.35 m/s = 0.42 m, so one deviation stays within the 0.45 m cost spread.
        self.warm_start = self.declare_parameter("social_warm_start", True).value
        self.warm_start_std = self.declare_parameter("social_warm_start_std", 0.35).value
        if not (math.isfinite(self.warm_start_std) and self.warm_start_std > 0):
            raise ValueError("social_warm_start_std must be positive")
        # People beside or behind the robot, whom only the LiDAR sees. Off: only people named by YOLO, as before.
        self.lidar_movers = self.declare_parameter("social_lidar_movers", False).value
        if self.lidar_movers and self.source != "fused":
            raise ValueError("social_lidar_movers needs social_source fused")
        # Seconds for which somebody who walked out of sight is still expected where their last forecast says, see memory.py.
        self.memory_s = self.declare_parameter("social_memory", 0.0).value
        if not 0 <= self.memory_s <= 4.0:
            raise ValueError("social_memory must be 0 to 4 s: the forecast ends at 4.8 s")
        if self.memory_s and not self.profile.joint:
            raise ValueError(f"social_memory needs a forecast with uncertainty over 4.8 s, {self.profile.name} has none")
        self.last_center = [0.0, 0.0]
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.last_now = 0
        self.rejected = 0
        self.reset_stream()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.grid = self.create_publisher(TimedGrid, "social/grid", qos)
        self.mask = self.create_publisher(TimedGrid, "social/occupancy", qos)
        self.slice = self.create_publisher(OccupancyGrid, "social/slice", 1)
        self.paths = self.create_publisher(MarkerArray, "social/paths", 1)
        self.status = self.create_publisher(String, "social/tracks", 1)
        if self.source == "yolo_rgbd":
            from dynamuhsim_perception_msgs.msg import HumanDetectionArray

            self.humans = self.create_subscription(
                HumanDetectionArray, HUMAN_TOPIC, self.receive, 1
            )
            topic = self.humans.topic_name
        elif self.source == "fused":
            from dynamuhsim_perception_msgs.msg import FusedObjectArray

            self.humans = self.create_subscription(
                FusedObjectArray, FUSED_TOPIC, self.receive, 1
            )
            topic = self.humans.topic_name
        else:
            self.dilate = self.declare_parameter("depth_dilate", True).value
            self.calibration = self.create_subscription(
                CameraInfo, "camera/camera/depth/camera_info", self.receive_info,
                qos_profile_sensor_data,
            )
            self.images = self.create_subscription(
                Image, DEPTH_TOPIC, self.receive, qos_profile_sensor_data
            )
            self.create_timer(1.0, self.match_image_qos)
            self.match_image_qos()
            topic = self.images.topic_name
        if self.lidar_movers or self.memory_s:
            self.scans = self.create_subscription(LaserScan, "/scan", self.receive_scan, qos_profile_sensor_data)
        self.create_timer(0.01, self.process)
        self.create_timer(0.05, self.report_waiting)
        self.get_logger().info(
            f"{self.source} + {self.profile.model} {self.profile.name} backend={self.predict.backend}: {topic} -> {self.grid.topic_name}"
        )

    def on_decision(self, msg):
        if msg.header.frame_id == "odom":
            self.decision = msg

    def decision_status(self):
        d = self.decision
        if d is None or not 0 <= self.get_clock().now().nanoseconds - Time.from_msg(
            d.header.stamp
        ).nanoseconds < 400_000_000:
            return None
        return dict(action=d.action, track_id=d.track_id, hypothesis=d.hypothesis,
                    ttc_s=d.ttc_s, tcpa_s=d.tcpa_s, dcpa_m=d.dcpa_m,
                    target_speed_mps=d.target_speed_mps, lateral_offset_m=d.lateral_offset_m,
                    grid_age_s=d.grid_age_s, weighted_spread=d.weighted_spread,
                    conflict_probability=d.conflict_probability,
                    person_left_probability=d.person_left_probability)

    def report_waiting(self):
        now = self.now_ns()
        if self.last_output_stamp is not None and 0 <= now - self.last_output_stamp <= MAX_AGE_NS:
            return
        if not self.paths.get_subscription_count():
            return
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id="odom")
        waiting = (
            "LiDAR + YOLO-RGBD EKF fusion + odom TF" if self.source == "fused"
            else "YOLO + aligned depth + odom TF" if self.source == "yolo_rgbd"
            else "depth + CameraInfo + odom TF"
        )
        state = {
            **self.profile.status(),
            "source": self.source,
            "base_xy": self.last_center, "tracks": [], "mode": self.mode,
            "backend": self.predict.backend,
            "health": f"WAITING for fresh {waiting}" if self.last_output_stamp is None
                      else "STALE INPUT - no valid social forecast",
        }
        self.paths.publish(markers(header, state, RADIUS))

    def match_image_qos(self):
        # The D435i may start after this node. Large Z16 images can lose fragments
        # with best effort. Request retransmission only when the publisher offers it.
        endpoints = self.get_publishers_info_by_topic(self.images.topic_name)
        if len(endpoints) != 1:
            return
        policy = endpoints[0].qos_profile.reliability
        if policy not in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT):
            return
        if policy != self.images.qos_profile.reliability:
            self.destroy_subscription(self.images)
            # Calibration belongs to a separate stream and may be published only once.
            self.pending.clear()
            self.tracker = new_tracker(self.profile, self.source, self.fused_ids)
            self.images = self.create_subscription(
                Image,
                DEPTH_TOPIC,
                self.receive,
                QoSProfile(depth=3, reliability=policy),
            )
            self.get_logger().info(f"Matched depth publisher QoS: {policy.name}")

    def reset_stream(self):
        self.decision = None
        self.last_output_stamp = None
        self.tracker = new_tracker(self.profile, self.source, self.fused_ids)
        self.pending = deque(maxlen=5)
        self.movers = Movers() if self.lidar_movers else None
        self.memory = Memory(round(self.memory_s * 1e9)) if self.memory_s else None
        self.scan_queue = deque(maxlen=20)
        self.info = None
        self.last_stamp = 0

    def now_ns(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_now:
            self.reset_stream()
        self.last_now = now
        return now

    def reject(self, reason):
        self.rejected += 1
        self.get_logger().warning(reason, throttle_duration_sec=3.0)

    def receive_scan(self, msg):
        if (self.movers is not None or self.memory is not None) and msg.header.frame_id:
            self.scan_queue.append(msg)

    def read_scans(self, stamp):
        """Scans in odom for the walkers and the memory. They wait here until odometry reaches them."""
        while self.scan_queue:
            scan = self.scan_queue[0]
            when = Time.from_msg(scan.header.stamp)
            try:
                laser = self.tf.lookup_transform("odom", scan.header.frame_id, when).transform
            except TransformException:
                if 0 <= stamp - when.nanoseconds < 10**9:
                    break
                self.scan_queue.popleft()
                continue
            self.scan_queue.popleft()
            ranges = np.asarray(scan.ranges, float)
            angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
            hit = np.isfinite(ranges) & (ranges > 0.15) & (ranges < 7.0)
            q, origin = laser.rotation, np.array([laser.translation.x, laser.translation.y])
            # First two rows of the rotation, so a LiDAR mounted upside down is right as well.
            x, y = np.cos(angles), np.sin(angles)
            ways = np.stack([(1 - 2 * (q.y**2 + q.z**2)) * x + 2 * (q.x * q.y - q.w * q.z) * y,
                             2 * (q.x * q.y + q.w * q.z) * x + (1 - 2 * (q.x**2 + q.z**2)) * y], 1)
            if self.movers is not None:
                self.movers.scan(when.nanoseconds, origin + ranges[hit, None] * ways[hit])
            if self.memory is not None:
                # Too near, 0 or NaN is no measurement: it never shows that a place is empty.
                told = ranges > 0.15
                self.memory.scan(when.nanoseconds, origin, np.arctan2(ways[told, 1], ways[told, 0]), ranges[told])

    def walkers(self, stamp, msg, transform):
        """IDs of LiDAR-only walkers in msg."""
        p, q = transform.translation, transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        unnamed = [o for o in msg.objects if o.class_id != 1 or o.semantic_confidence < 0.25]
        return self.movers.select(stamp, unnamed, (p.x, p.y, yaw))

    def receive_info(self, msg):
        prev = self.info
        if prev is not None and (
            prev.header.frame_id != msg.header.frame_id
            or (prev.width, prev.height) != (msg.width, msg.height)
            or not np.array_equal(prev.p, msg.p)
        ):
            self.reset_stream()
        self.info = msg

    def receive(self, msg):
        now = self.now_ns()
        if (
            (self.source in ("yolo_rgbd", "fused") and msg.header.frame_id != "odom")
            or not msg.header.frame_id
            or msg.header.frame_id.startswith("/")
            or msg.header.stamp.sec < 0
            or msg.header.stamp.nanosec >= 1_000_000_000
        ):
            self.reject("Malformed observation frame or timestamp")
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        max_age = 400_000_000 if self.source == "fused" else MAX_AGE_NS
        if stamp <= 0 or not 0 <= now - stamp <= max_age:
            self.reject("Expected fresh observations in the ROS clock")
            return
        if stamp <= self.last_stamp:
            self.reject("Duplicate or out-of-order observation timestamp")
            return
        inputs = (self.humans,) if self.source in ("yolo_rgbd", "fused") else (self.images, self.calibration)
        if any(self.count_publishers(sub.topic_name) > 1 for sub in inputs):
            self.reset_stream()
            self.reject("Multiple observation publishers. Run only one detector and camera driver.")
            return
        self.last_stamp = stamp
        self.pending.append((stamp, msg))
        self.process()

    def process(self):
        now = self.now_ns()
        max_age = 400_000_000 if self.source == "fused" else MAX_AGE_NS
        while self.pending and now - self.pending[0][0] > max_age:
            self.pending.popleft()
            self.reject("Observation expired. Check sensor streams and odom TF at image time.")
        if not self.pending or (self.source == "depth" and self.info is None):
            return

        # Odometry may lag by more than one frame. Pick the newest transformable
        # image, retaining newer ones for a later timer tick without blocking TF.
        for stamp, msg in reversed(self.pending):
            when = Time.from_msg(msg.header.stamp)
            try:
                base = self.tf.lookup_transform("odom", "base_footprint", when)
                if self.source == "depth":
                    camera = self.tf.lookup_transform("odom", msg.header.frame_id, when)
                break
            except TransformException:
                continue
        else:
            return
        # Bound work on 30 FPS streams while keeping E09's normal 15 FPS.
        while self.pending and self.pending[0][0] <= stamp:
            self.pending.popleft()
        if self.tracker.time is not None and stamp - self.tracker.time < 55_000_000:
            return

        start = perf_counter()
        people = None
        try:
            self.read_scans(stamp)
            if self.source == "yolo_rgbd":
                # The detector already localized all people in odom. No raw images,
                # point cloud, second camera TF lookup or geometry pass in Python.
                p = base.transform.translation
                center = np.array([p.x, p.y])
                points = human_points(msg)
            elif self.source == "fused":
                p = base.transform.translation
                center = np.array([p.x, p.y])
                walkers = self.walkers(stamp, msg, base.transform) if self.movers is not None else ()
                people = fused_points(msg, walkers)
                points = [person.xy for person in people]
            else:
                from depth_geometry import read_depth

                robot, _ = pose(base.transform)
                center = robot[:2]
                optical = pose(camera.transform)
                points = read_depth(msg, self.info, optical, robot[2], self.dilate)
            sensed = perf_counter()
            native = isinstance(self.tracker, FusedHistories)
            if native and self.memory is not None:
                people = self.memory.back(stamp, people, self.tracker)
            ready, warm = self.tracker.step(stamp, center, people if native else points)
            starts, spreads, unseen = {}, {}, []
            if native and self.warm_start and self.profile.history_ns == STEP_NS:
                new = {str(p.id): p for p in people if str(p.id) in warm}
                starts = {key: p.start_velocity(self.warm_start_std) for key, p in new.items()}
                starts = {key: velocity for key, velocity in starts.items() if velocity is not None}
                if self.profile.joint:
                    spreads = {key: new[key].spread(np.arange(SAMPLES) * 0.1) for key in starts}
                    starts = {key: velocity for key, velocity in starts.items() if spreads[key] is not None}
            with_mask = bool(self.mask.get_subscription_count())
            if self.profile.joint:
                paths, covs, tracks, messages = dual_forecast(
                    self.predict, self.tracker, stamp, ready, warm, starts, spreads)
                if self.memory is not None:
                    self.memory.learn(stamp, messages, self.tracker)
                    more = remembered(self.memory.missing(
                        stamp, center, warm | {key: h[-1] for key, h in ready.items()}, self.tracker))
                    paths, covs, unseen, messages = [*paths, *more[0]], [*covs, *more[1]], more[2], [*messages, *more[3]]
                origin, costs, mask = self.predict.raster(center, paths, covs, with_mask=with_mask)
            else:
                if self.predict.stateful is True:
                    self.predict.observe(self.tracker)
                paths, tracks = forecast(self.predict, ready, warm, starts, stamp)
                origin, costs, mask = self.predict.raster(center, paths, with_mask=with_mask)
                messages = predictive_tracks(ready, warm, starts, paths) if self.planning == "predictive" else []
        except ValueError as exc:
            self.reject(str(exc))
            return
        header = Header(stamp=msg.header.stamp, frame_id="odom")
        grid = grid_message(header, origin, costs, self.profile.step_ns)
        if self.planning == "predictive":
            grid.forecasts = messages
        age = self.get_clock().now().nanoseconds - stamp
        max_age = 400_000_000 if self.source == "fused" else MAX_AGE_NS
        if not 0 <= age <= max_age:
            self.reject("Forecast expired during computation")
            return
        self.grid.publish(grid)
        self.last_output_stamp = stamp
        self.last_center = center.tolist()
        compute = (perf_counter() - start) * 1000
        if mask is not None:
            self.mask.publish(grid_message(header, origin, mask, self.profile.step_ns))
        if self.slice.get_subscription_count():
            view = OccupancyGrid(header=header)
            view.info.width = view.info.height = SIZE
            view.info.resolution = RESOLUTION
            view.info.origin.position.x = grid.origin_x
            view.info.origin.position.y = grid.origin_y
            view.info.origin.orientation.w = 1.0
            view.data = array("b", preview_slice(costs, self.profile.step_ns).tobytes())
            self.slice.publish(view)
        if self.paths.get_subscription_count() or self.status.get_subscription_count():
            if self.source == "yolo_rgbd":
                heights = {}
                sensors = {"yolo_rgbd": {
                    "frame": msg.camera_frame_id,
                    "candidates": len(msg.detections),
                    "invalid_poses": len(msg.detections) - len(points),
                    "inference_ms": msg.inference_time_ms if math.isfinite(msg.inference_time_ms) else None,
                    "processing_ms": msg.processing_time_ms if math.isfinite(msg.processing_time_ms) else None,
                }}
            elif self.source == "fused":
                heights = {}
                sensors = {"fused": {
                    "frame": msg.header.frame_id,
                    "total_objects": len(msg.objects),
                    "forecast_candidates": len(points),
                    "lidar_walkers": len(walkers),
                }}
            else:
                height = float(optical[0][2] - robot[2])
                heights = {msg.header.frame_id: height}
                sensors = {"depth": {
                    "frame": msg.header.frame_id, "height_m": height,
                    "image_wh": [msg.width, msg.height], "encoding": msg.encoding,
                    "dilate": self.dilate, "candidates": len(points),
                }}
            sensing_ms = (sensed - start) * 1000
            state = {
                **self.profile.status(),
                "backend": self.predict.backend,
                "mode": self.mode,
                "raster_backend": "cuda" if paths and self.predict.backend == "tensorrt" else "cpu",
                "source": self.source,
                "detector": "lidar+yolo_fusion" if self.source == "fused" else "yolo26n" if self.source == "yolo_rgbd" else "geometry",
                "field": "isotropic",
                "frame": "odom",
                "stamp": stamp * 1e-9,
                "base_xy": center.tolist(),
                "tracks": tracks,
                "social_planning": self.planning,
                "decision": self.decision_status(),
                "motion": [{"id": f.id, "vx": f.vx, "vy": f.vy, "turning": f.turning}
                           for f in grid.forecasts],
                "warm_start": native and self.warm_start,
                "warming_tracks": [
                    {"id": key, "xy": xy.tolist(),
                     **({"forecast_source": "velocity", "path": path[1:].tolist()} if key in starts
                        else {"forecast_source": "hold"})}
                    for (key, xy), path in zip(warm.items(), paths)
                ],
                "unseen": unseen,
                "heights_m": heights,
                "sensors": sensors,
                "detections": len(points),
                "warming": len(warm),
                "coasting": self.tracker.coasting,
                "fused_ids": native,
                "measurement_age_ms": {
                    key: round((stamp - self.tracker.samples[key][-1][0]) / 1e6, 1) for key in (*ready, *warm)
                } if native else None,
                "dropped": len(points) - (len(paths) - len(unseen)) + self.tracker.coasting,
                "rejected": self.rejected,
                "age_ms": age / 1e6,
                "sensing_ms": sensing_ms,
                "tracking_to_grid_ms": compute - sensing_ms,
                "compute_ms": compute,
                "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
                / 1024,
            }
            if self.status.get_subscription_count():
                self.status.publish(String(data=json.dumps(state, allow_nan=False)))
            if self.paths.get_subscription_count():
                self.paths.publish(markers(header, state, RADIUS))


def self_test_dual(predict):
    """Run the deployed tracker, both networks, the raster and the message bindings."""
    for n in (1, 4, 12):
        tracker, samples = Tracker(DUAL.history_ns), []
        for i in range(70):
            stamp = 1_000_000_000 + i * 100_000_000
            xy = [[2.0 - 0.06 * i * np.cos(k), 0.7 * k - 4 + 0.06 * i * np.sin(k)] for k in range(n)]
            ready, warm = tracker.step(stamp, np.zeros(2), xy)
            start = perf_counter()
            paths, covs, _, messages = dual_forecast(predict, tracker, stamp, ready, warm)
            origin, costs, _ = predict.raster(np.zeros(2), paths, covs, with_mask=False)
            grid = grid_message(Header(frame_id="odom"), origin, costs, DUAL.step_ns)
            grid.forecasts = messages
            if i >= 20:
                samples.append((perf_counter() - start) * 1000)
        if len(messages) != n or len(grid.data) != 13 * SIZE * SIZE or not costs.any():
            raise RuntimeError("Invalid dual forecast")
        print(f"{predict.backend} {predict.profile.name} + grid, N={n}, p95={np.percentile(samples, 95):.2f} ms")
    print("Social-STGCNN self-test OK")
    predict.close()


def main():
    if sys.argv[1:2] == ["--self-test"]:
        predict = load_predictor(sys.argv[2] if len(sys.argv) > 2 else "full52")
        if predict.profile.joint:
            self_test_dual(predict)
            return
        # Also exercise the native ROS message bindings in the deployed interpreter.
        sample = np.arange(32).reshape(2, 8, 2) * 0.04
        if predict.profile.model == "tutr":
            # Two people passing at 1 m/s. Their best mode leads by 0.31 (0.26 for tutr_robust), so FP16 rounding cannot swap it.
            walk = np.arange(8) * 0.1
            sample = np.stack([np.c_[walk, 0 * walk], np.c_[2 - walk, 1 + 0 * walk]])
        reference = {"full52": [[1.5888495, 1.4093304], [2.2176466, 2.0816998]],
                     "eth": [[1.6611633, 1.0943942], [2.7521498, 1.7971512]],
                     "cv8": [[1.52, 1.56], [2.16, 2.2]],
                     "imm": [[1.52, 1.56], [2.16, 2.2]],  # the walk itself: the filter still settles after 0.7 s
                     "tutr": [[1.8549707, 0.0108221], [0.1450289, 0.9891781]],
                     "full52_robust": [[1.5134256, 1.4423106], [2.1327057, 2.0726342]],
                     "tutr_robust": [[1.8305247, 0.0087703], [0.1694748, 0.99123]]}[predict.profile.name]
        np.testing.assert_allclose(predict(sample)[:, -1], reference, atol=predict.tolerance)
        for n in (1, 4, 8, 12):
            h = {str(i): sample[i % 2] for i in range(n)}
            samples = []
            for i in range(55):
                start = perf_counter()
                paths, _ = forecast(predict, h, {})
                origin, costs, _ = predict.raster(np.zeros(2), paths)
                grid = grid_message(Header(frame_id="odom"), origin, costs, predict.profile.step_ns)
                if len(grid.data) != 13 * SIZE * SIZE or not costs.any():
                    raise RuntimeError("Invalid grid")
                if i >= 5:
                    samples.append((perf_counter() - start) * 1000)
            p50, p95 = np.percentile(samples, (50, 95))
            print(f"{predict.backend} {predict.profile.name} + grid, N={n}, p50={p50:.2f} ms, p95={p95:.2f} ms")
        print(f"{predict.profile.name} self-test OK")
        predict.close()
        return
    rclpy.init()
    node = SocialForecast()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # The terminal and launch can both deliver SIGINT during teardown.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
        node.predict.close()


if __name__ == "__main__":
    main()
