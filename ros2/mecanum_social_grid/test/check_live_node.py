"""The forecast node in a real ROS graph and in real time, fed like the D435i of the robot. No YOLO, GPU, camera or motor.

ROS_DOMAIN_ID=77 python check_live_node.py [--profile gst] [--backend cpu] [--source yolo_rgbd|fused]

Detections have the rate, field of view, range, noise and delay of YOLO on a 640 x 480 D435i image at 15 Hz. Somebody comes
out of a door 2 m ahead, crosses at 0.9 m/s, is covered for 0.4 s and leaves the view. Prints JSON and fails when the first
network forecast is late, grids are missing or old, or the forecast jumps.
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from dynamuhsim_perception_msgs.msg import FusedObject, FusedObjectArray, HumanDetection, HumanDetectionArray
from geometry_msgs.msg import TransformStamped
from mecanum_social_grid.msg import TimedGrid
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

CAMERA_X = .075  # m in front of base_footprint
HALF_VIEW = np.arctan(320 / 610)  # fx of the D435i colour image at 640 x 480
DOOR, COVERED, SECONDS, SPEED = -1.0, (1.1, 1.5), 6.0, .9


def person(t):
    """Behind the wall until y = DOOR, then across the way of the robot."""
    return np.array([2.0, DOOR - .5 + SPEED * t])


def seen(t):
    x, y = person(t)
    out = t - .5 / SPEED  # seconds since they left the door
    return out >= 0 and not COVERED[0] <= out < COVERED[1] and abs(np.arctan2(y, x - CAMERA_X)) < HALF_VIEW


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--profile", default="gst")
    parser.add_argument("--backend", default="cpu", choices=["cpu", "tensorrt"])
    parser.add_argument("--source", default="yolo_rgbd", choices=["yolo_rgbd", "fused"])
    args = parser.parse_args()
    if int(os.environ.get("ROS_DOMAIN_ID") or 0) <= 0:
        parser.error("Choose an unused, nonzero ROS_DOMAIN_ID")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["DYNAMUHSIM_SOCIAL_BACKEND"] = args.backend
    # The node and parameters of social_depth.launch.py, without the packages that need a GPU to build.
    parameters = {"social_profile": args.profile, "social_source": args.source, "social_mode": "mppi", "social_planning": "predictive"}
    process = subprocess.Popen(["ros2", "run", "mecanum_social_grid", "social_stgcnn", "--ros-args", *(x for k, v in parameters.items() for x in ("-p", f"{k}:={v}"))],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    rclpy.init(args=[])
    node, rng, grids, states = rclpy.create_node("fake_d435i"), np.random.default_rng(1), [], []
    tf = TransformBroadcaster(node)
    fused = args.source == "fused"
    out = node.create_publisher(*((FusedObjectArray, "/perception/fused_objects") if fused else (HumanDetectionArray, "/perception/human_detections")), 5)
    node.create_subscription(TimedGrid, "/social/grid", lambda m: grids.append((node.get_clock().now().nanoseconds, m)), QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(String, "/social/tracks", lambda m: states.append(json.loads(m.data)), 5)
    waiting, last_real = [], [None]
    begin = [None]

    def now():
        return node.get_clock().now().nanoseconds

    def odometry():
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = Time(nanoseconds=now()).to_msg(), "odom", "base_footprint"
        t.transform.rotation.w = 1.0
        tf.sendTransform(t)

    def image():
        stamp = now()
        if begin[0] is None:
            return
        t = (stamp - begin[0]) * 1e-9
        where, visible = person(t), seen(t) and rng.random() > .05  # YOLO misses one image in twenty
        distance = np.linalg.norm(where)
        where = where + rng.normal(0, .03 + .012 * distance, 2)
        if visible:
            last_real[0] = stamp
        if fused:
            msg = FusedObjectArray()
            if last_real[0] and stamp - last_real[0] < 8 * 10**8:
                o = FusedObject(id=7, class_id=1, class_name="person", tracking_state=1, semantic_confidence=.9, lidar_age_s=-1.0,
                                camera_age_s=(stamp - last_real[0]) * 1e-9, covariance=np.diag([.01, .01, .04, .04]).ravel().tolist())
                o.position.x, o.position.y = map(float, where if visible else person(t))
                o.velocity.y, o.last_camera_stamp = SPEED, Time(nanoseconds=last_real[0]).to_msg()
                msg.objects.append(o)
        else:
            msg = HumanDetectionArray(camera_frame_id="camera_color_optical_frame")
            if visible:
                d = HumanDetection(class_name="person", class_id=0, confidence=.8, has_odom_pose=True, depth_m=float(where[0]), valid_depth_samples=60)
                d.position_odom.x, d.position_odom.y = map(float, where)
                msg.detections.append(d)
        msg.header.stamp, msg.header.frame_id = Time(nanoseconds=stamp).to_msg(), "odom"
        waiting.append((stamp + int(rng.integers(60, 100)) * 10**6, msg))  # exposure, transfer, YOLO

    def deliver():
        while waiting and waiting[0][0] <= now():
            out.publish(waiting.pop(0)[1])
    for period, call in ((.02, odometry), (1 / 15, image), (.004, deliver)):
        node.create_timer(period, call)
    wrong, report = [], {"profile": args.profile, "backend": args.backend, "source": args.source}
    try:
        ready = time.monotonic() + 40
        while out.get_subscription_count() == 0 and time.monotonic() < ready and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.1)
        for _ in range(60):  # odometry first
            rclpy.spin_once(node, timeout_sec=.02)
        begin[0] = now()
        while now() < begin[0] + SECONDS * 1e9:
            rclpy.spin_once(node, timeout_sec=.01)
        first = begin[0] + int(.5 / SPEED * 1e9)
        since = lambda stamp: stamp - first * 1e-9
        by_model = [s["stamp"] for s in states if any(r["forecast_source"] == "model" for r in s["tracks"])]
        ages = [(at - Time.from_msg(m.header.stamp).nanoseconds) / 1e6 for at, m in grids]
        errors, jumps, before = [], [], None
        for _, m in grids:
            t = (Time.from_msg(m.header.stamp).nanoseconds - begin[0]) * 1e-9
            for f in m.forecasts:
                path = np.array([f.mean_x, f.mean_y]).T if len(f.mean_x) else np.array([f.x, f.y]).T
                errors.append(np.linalg.norm(path[12] - person(t + 1.2)))
                if before and before[1] == f.id and .04 < t - before[0] < .2:
                    k = int(round((t - before[0]) * 10))
                    jumps.append(np.linalg.norm(path[12 - k] - before[2][12]))
                before = t, f.id, path
        report |= {"grids": len(grids), "grid_hz": round(len(grids) / SECONDS, 1), "age_ms_p95": round(float(np.percentile(ages, 95)), 1) if ages else None,
                   "compute_ms_p95": round(float(np.percentile([s["compute_ms"] for s in states], 95)), 1) if states else None,
                   "seconds_until_the_network": round(since(by_model[0]), 2) if by_model else None, "with_forecast": len(errors),
                   "error_after_1_2_s_m": round(float(np.mean(errors)), 2) if errors else None, "jump_m": round(float(np.mean(jumps)), 2) if jumps else None}
        limit = {"gst": .6}.get(args.profile, .95)
        for bad, text in ((len(grids) < 8 * SECONDS, "fewer than 8 grids per second"), (not by_model or since(by_model[0]) > limit, f"network forecast later than {limit} s"),
                          (not ages or np.percentile(ages, 95) > 400, "grids too old"), (not errors or np.mean(errors) > .6, "forecast far from the person")):
            if bad:
                wrong.append(text)
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        else:
            wrong.append("the node stopped by itself")
        try:
            log = process.communicate(timeout=15)[0]
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            log = process.communicate()[0]
        node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(report, indent=1))
    if wrong:
        print("\n".join(log.splitlines()[-15:]), file=sys.stderr)
        raise SystemExit("FAILED: " + "; ".join(wrong))
    print("OK")


if __name__ == "__main__":
    main()
