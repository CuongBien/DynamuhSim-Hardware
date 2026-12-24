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
from mecanum_social_grid.msg import SocialDecision, TimedGrid, TrackForecast
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String
from ros_predictor import configured_predictor, load_predictor
from stgcnn_core import (
    DUAL,
    ETH,
    STILL_SIGMA,
    TRACK_SIGMA,
    MAX_AGE_NS,
    RADIUS,
    RESOLUTION,
    SIZE,
    preview_slice,
    forecast,
)
from tf2_ros import Buffer, TransformException, TransformListener
from tracking import Tracker, recent_motion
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


def predictive_tracks(ready, paths):
    """Pair only fully observed tracks with their final rasterized paths."""
    forecasts = []
    for (key, history), path in zip(ready.items(), paths, strict=True):
        velocity, turning = recent_motion(history)
        forecasts.append(TrackForecast(
            id=int(key), x=path[:, 0].tolist(), y=path[:, 1].tolist(),
            vx=float(velocity[0]), vy=float(velocity[1]), turning=turning,
        ))
    return forecasts


PLANES = slice(0, 25, 2)  # the grid uses every second 100 ms sample, 0..2.4 s


def dual_forecast(predict, tracker, stamp, ready, warm):
    """Join both checkpoints. Return grid paths and covariances, dashboard rows and messages."""
    t = np.arange(0, 25, 2) * 0.1
    still = np.interp(t, np.arange(13) * 0.4, np.r_[0.0, STILL_SIGMA])
    waiting = ((still**2) + TRACK_SIGMA**2)[:, None, None] * np.eye(2)
    paths = [np.tile(xy, (13, 1)) for xy in warm.values()]
    covs = [waiting for _ in warm]
    if not ready:
        return paths, covs, [], []
    motion = [recent_motion(h) for h in ready.values()]
    long = [tracker.tracks[key].long_history(stamp, h[-1], ETH.step_ns) for key, h in ready.items()]
    mean, cov, held = predict(list(ready.values()), long, [m[0] for m in motion], [m[1] for m in motion])
    rows, messages = [], []
    for i, (key, h) in enumerate(ready.items()):
        velocity, turning = motion[i]
        paths.append(mean[i, PLANES])
        covs.append(cov[i, PLANES])
        rows.append({"id": key, "xy": h[-1].tolist(), "held": bool(held[i]), "history": h.tolist(),
                     "nn": mean[i, 2:25:2].tolist(), "far": mean[i, 24::4].tolist(),
                     "cov": cov[i, 2:25:2].tolist()})
        messages.append(TrackForecast(
            id=int(key), x=mean[i, :13, 0].tolist(), y=mean[i, :13, 1].tolist(),
            vx=float(velocity[0]), vy=float(velocity[1]), turning=turning,
            mean_x=mean[i, :, 0].tolist(), mean_y=mean[i, :, 1].tolist(),
            cov_xx=cov[i, :, 0, 0].tolist(), cov_xy=cov[i, :, 0, 1].tolist(), cov_yy=cov[i, :, 1, 1].tolist(),
            standing=bool(np.linalg.norm(velocity) < 0.15),
        ))
    return paths, covs, rows, messages


def pose(tf):
    from depth_geometry import transform

    p, q = tf.translation, tf.rotation
    return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


DEPTH_TOPIC = "camera/camera/depth/image_rect_raw"
HUMAN_TOPIC = "/perception/human_detections"
FUSED_TOPIC = "/perception/fused_objects"


def fused_points(msg):
    """Extract confirmed/coasted fused people (CLASS_PERSON with live semantic confidence) in odom."""
    if msg.header.frame_id != "odom":
        raise ValueError("Expected fused objects in odom")
    points = []
    for obj in msg.objects:
        # TRACKING_TENTATIVE=0; CLASS_PERSON=1
        if obj.tracking_state == 0:
            continue
        if obj.class_id != 1 or obj.semantic_confidence < 0.25:
            continue
        p = obj.position
        if all(map(math.isfinite, (p.x, p.y))):
            points.append((float(p.x), float(p.y)))
    return points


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
        if self.planning not in ("grid", "predictive") or (
            self.planning == "predictive" and (self.profile.name == "eth" or self.mode != "mppi")
        ):
            raise ValueError("predictive requires MPPI and the dual or Full52 profile")
        self.decision = None
        if self.planning == "predictive":
            self.create_subscription(SocialDecision, "/social/decision", self.on_decision, 1)
        self.source = self.declare_parameter("social_source", "yolo_rgbd").value
        if self.source not in ("yolo_rgbd", "fused", "depth"):
            raise ValueError("social_source must be yolo_rgbd, fused or depth")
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
        self.create_timer(0.01, self.process)
        self.create_timer(0.05, self.report_waiting)
        self.get_logger().info(
            f"{self.source} + Social-STGCNN {self.profile.name} backend={self.predict.backend}: {topic} -> {self.grid.topic_name}"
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
            self.tracker = Tracker(self.profile.history_ns)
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
        self.tracker = Tracker(self.profile.history_ns)
        self.pending = deque(maxlen=5)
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
        try:
            if self.source == "yolo_rgbd":
                # The detector already localized all people in odom. No raw images,
                # point cloud, second camera TF lookup or geometry pass in Python.
                p = base.transform.translation
                center = np.array([p.x, p.y])
                points = human_points(msg)
            elif self.source == "fused":
                p = base.transform.translation
                center = np.array([p.x, p.y])
                points = fused_points(msg)
            else:
                from depth_geometry import read_depth

                robot, _ = pose(base.transform)
                center = robot[:2]
                optical = pose(camera.transform)
                points = read_depth(msg, self.info, optical, robot[2], self.dilate)
            sensed = perf_counter()
            ready, warm = self.tracker.step(stamp, center, points)
            with_mask = bool(self.mask.get_subscription_count())
            if self.profile is DUAL:
                paths, covs, tracks, messages = dual_forecast(self.predict, self.tracker, stamp, ready, warm)
                origin, costs, mask = self.predict.raster(center, paths, covs, with_mask=with_mask)
            else:
                paths, tracks = forecast(self.predict, ready, warm)
                origin, costs, mask = self.predict.raster(center, paths, with_mask=with_mask)
                messages = predictive_tracks(ready, paths[len(warm):]) if self.planning == "predictive" else []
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
                "model": "stgcnn",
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
                "warming_tracks": [{"id": key, "xy": xy.tolist()} for key, xy in warm.items()],
                "heights_m": heights,
                "sensors": sensors,
                "detections": len(points),
                "warming": len(warm),
                "coasting": self.tracker.coasting,
                "dropped": len(points) - len(paths) + self.tracker.coasting,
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
        print(f"{predict.backend} dual + grid, N={n}, p95={np.percentile(samples, 95):.2f} ms")
    print("Social-STGCNN self-test OK")
    predict.close()


def main():
    if sys.argv[1:2] == ["--self-test"]:
        predict = load_predictor(sys.argv[2] if len(sys.argv) > 2 else "full52")
        if predict.profile is DUAL:
            self_test_dual(predict)
            return
        # Also exercise the native ROS message bindings in the deployed interpreter.
        sample = np.arange(32).reshape(2, 8, 2) * 0.04
        np.testing.assert_allclose(
            predict(sample)[:, -1],
            [[1.6611633, 1.0943942], [2.7521498, 1.7971512]] if predict.profile.name == "eth"
            else [[1.5888495, 1.4093304], [2.2176466, 2.0816998]],
            atol=1e-4,
        )
        for n in (1, 4, 12):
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
            print(f"{predict.backend} {predict.profile.name} + grid, N={n}, p95={np.percentile(samples, 95):.2f} ms")
        print("Social-STGCNN self-test OK")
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
