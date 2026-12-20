#!/usr/bin/python3
"""Closed-loop drive check: no stall between MPPI, velocity smoother and CommandOwner.

Runs the real controller_server (MPPI + local costmap), velocity_smoother and
collision_monitor with the runtime YAML that navigation.launch.py builds, against a
kinematic base that applies the real CommandOwner rules. Sends forward, sideways and
diagonal FollowPath goals and checks that every goal succeeds and that vy is consistent
along the chain (DiffDrive: always 0; Omni with strafe: not stripped by the smoother).

Everything runs in a private ROS domain on localhost: it never talks to the robot.
Motors, drivers and the Website are not involved. Takes about one minute.

  ros2 run mecanum_social_grid drive_check.py                      # branch defaults
  ros2 run mecanum_social_grid drive_check.py --allow-strafe false
  ros2 run mecanum_social_grid drive_check.py --shaped             # use_traversability_safety path
"""

import argparse
import json
import math
import os
import random
import runpy
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

GOALS = [("forward_1.5m", 1.5, 0.0), ("left_1.0m", 0.0, 1.0),
         ("diagonal_1.0_-0.8", 1.0, -0.8), ("right_0.6m", 0.0, -0.6)]
STAGES = ("/cmd_vel_nav", "/cmd_vel_smoothed", "/cmd_vel_nav_checked")


def runtime_yaml(out, overrides):
    """navigation.launch.py's _nav2_bringup_setup with declared defaults, as ros2 launch."""
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    nav = Path(get_package_share_directory("dynamuhsim_navigation"))
    launch = runpy.run_path(str(nav / "launch/navigation.launch.py"))
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in launch["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument) and action.name not in context.launch_configurations:
            action.execute(context)
    context.launch_configurations.update(odom_source="wheel_ekf", use_depth_costmap="false")
    tmp = tempfile.TemporaryDirectory()
    with tmp, patch.object(tempfile, "TemporaryDirectory", return_value=tmp):
        launch["_nav2_bringup_setup"](context)
        out.write_bytes((Path(tmp.name) / "nav2.yaml").read_bytes())
    return context.launch_configurations["allow_strafe"].lower() == "true", nav


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--allow-strafe", choices=("true", "false"), help="default: branch launch default")
    parser.add_argument("--shaped", action="store_true",
                        help="CommandOwner shaping as with use_traversability_safety:=true")
    parser.add_argument("--social", action="store_true", help="social_mode:=mppi (critic without a grid)")
    parser.add_argument("--timeout", type=float, default=45.0, help="seconds per goal")
    args = parser.parse_args()

    # Private domain before rclpy starts: never reach the robot's graph.
    os.environ["ROS_DOMAIN_ID"] = str(random.randint(150, 230))
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    work = Path(tempfile.mkdtemp(prefix="drive_check_"))
    params = work / "nav2.yaml"
    overrides = {}
    if args.allow_strafe:
        overrides["allow_strafe"] = args.allow_strafe
    if args.social:
        overrides["social_mode"] = "mppi"
    strafe, nav = runtime_yaml(params, overrides)

    import rclpy
    import yaml
    from action_msgs.msg import GoalStatus
    from dynamuhsim_control.ros_node import CommandOwner
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Odometry, Path as NavPath
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    cfg = yaml.safe_load(params.read_text())
    mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = cfg["velocity_smoother"]["ros__parameters"]
    owner_cfg = yaml.safe_load((nav / "config/control_owner.yaml").read_text())["control_owner"]["ros__parameters"]
    checked = not args.shaped

    def quat(yaw):
        return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)

    class Owner(SimpleNamespace):
        """CommandOwner.on_nav + tick for an authorised autonomous lease."""

        def __call__(self, msg):
            if checked and not self.allow_strafe and msg.linear.y != 0.0:
                self.stops += 1  # policy.stop('Collision-checked command includes disabled strafe')
                return (0.0, 0.0, 0.0)
            cmd = (msg.linear.x, msg.linear.y if self.allow_strafe else 0.0, msg.angular.z)
            if cmd == (0.0, 0.0, 0.0):
                return cmd
            if checked:
                scale = min(1.0 / max(1.0, abs(a) / lim) for a, lim in zip(cmd, self.policy.limits))
                return tuple(a * scale for a in cmd)
            return CommandOwner._shape_command(self, cmd)

    owner = Owner(
        allow_strafe=strafe, forward_step_threshold=0.0, _cm_stop=False, stops=0,
        preserve_curvature=owner_cfg["preserve_curvature"],
        vx_deadband=owner_cfg["vx_deadband"], vy_deadband=owner_cfg["vy_deadband"],
        wz_deadband=owner_cfg["wz_deadband"], min_vx_active=owner_cfg["min_vx_active"],
        min_vy_active=owner_cfg["min_vy_active"], min_wz_active=owner_cfg["min_wz_active"],
        policy=SimpleNamespace(limits=tuple(owner_cfg[k] for k in ("max_vx", "max_vy", "max_wz")),
                               source="autonomous"),
    )

    class Base(Node):
        def __init__(self):
            super().__init__("drive_check_base")
            self.reset()
            self.tf = TransformBroadcaster(self)
            mount = TransformStamped()
            mount.header.frame_id, mount.child_frame_id = "base_footprint", "laser_frame"
            mount.transform.translation.x, mount.transform.translation.z = 0.06, 0.24
            mount.transform.rotation.w = 1.0
            self.static = StaticTransformBroadcaster(self)
            self.static.sendTransform(mount)
            self.odom = self.create_publisher(Odometry, "/odometry/filtered", 10)
            self.scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
            for topic in STAGES:
                self.create_subscription(Twist, topic, lambda m, t=topic: self.peak(t, m.linear.y), 10)
            self.create_subscription(Twist, "/cmd_vel_nav_checked", self.command, 10)
            self.last = time.monotonic()
            self.create_timer(0.02, self.step)
            self.create_timer(0.1, self.publish_scan)

        def reset(self):
            self.x = self.y = self.th = 0.0
            self.v = [0.0, 0.0, 0.0]
            self.target, self.cmd_at, self.peaks = (0.0, 0.0, 0.0), 0.0, {}

        def peak(self, key, vy):
            self.peaks[key] = max(self.peaks.get(key, 0.0), abs(vy))

        def command(self, msg):
            self.target, self.cmd_at = owner(msg), time.monotonic()
            self.peak("owner_out", self.target[1])

        def step(self):
            now = time.monotonic()
            dt, self.last = now - self.last, now
            live = now - self.cmd_at < owner_cfg["command_timeout_s"]
            target = self.target if live else (0.0, 0.0, 0.0)
            gain = min(1.0, dt / 0.1)  # first-order wheel response, tau 0.1 s
            self.v = [v + (t - v) * gain for v, t in zip(self.v, target)]
            vx, vy, wz = self.v
            self.x += (vx * math.cos(self.th) - vy * math.sin(self.th)) * dt
            self.y += (vx * math.sin(self.th) + vy * math.cos(self.th)) * dt
            self.th += wz * dt
            stamp = self.get_clock().now().to_msg()
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, "odom", "base_footprint"
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = quat(self.th)
            self.tf.sendTransform(tf)
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", "base_footprint"
            odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
            odom.pose.pose.orientation = r
            odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = vx, vy, wz
            self.odom.publish(odom)

        def publish_scan(self):
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = self.get_clock().now().to_msg(), "laser_frame"
            scan.angle_min, scan.angle_increment = -math.pi, 2 * math.pi / 360
            scan.angle_max = scan.angle_min + 359 * scan.angle_increment
            scan.range_min, scan.range_max = 0.15, 12.0
            scan.ranges = [float("inf")] * 360
            self.scan.publish(scan)

    lib = Path("/opt/ros/jazzy/lib")
    procs = []

    def start(cmd, name):
        log = open(work / f"{name}.log", "w")
        procs.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))

    rclpy.init()
    base = Base()
    results = []
    try:
        start([str(lib / "nav2_controller/controller_server"), "--ros-args", "--params-file", str(params),
               "-r", "cmd_vel:=cmd_vel_nav"], "controller_server")
        start([str(lib / "nav2_velocity_smoother/velocity_smoother"), "--ros-args", "--params-file",
               str(params), "-r", "cmd_vel:=cmd_vel_nav"], "velocity_smoother")
        start([str(lib / "nav2_collision_monitor/collision_monitor"), "--ros-args", "--params-file",
               str(params)], "collision_monitor")
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            rclpy.spin_once(base, timeout_sec=0.05)
        start([str(lib / "nav2_lifecycle_manager/lifecycle_manager"), "--ros-args", "-p", "autostart:=true",
               "-p", "node_names:=['controller_server','velocity_smoother','collision_monitor']"],
              "lifecycle_manager")
        client = ActionClient(base, FollowPath, "follow_path")
        end = time.monotonic() + 40
        while not client.server_is_ready() and time.monotonic() < end:
            rclpy.spin_once(base, timeout_sec=0.1)
        if not client.server_is_ready():
            raise RuntimeError(f"controller_server did not activate, see {work}")
        for name, dx, dy in GOALS:
            base.reset()
            owner.stops = 0
            settle = time.monotonic() + 1.0
            while time.monotonic() < settle:
                rclpy.spin_once(base, timeout_sec=0.05)
            path = NavPath()
            path.header.frame_id, path.header.stamp = "odom", base.get_clock().now().to_msg()
            n = int(math.hypot(dx, dy) / 0.025) + 1
            for i in range(n):
                pose = PoseStamped(header=path.header)
                pose.pose.position.x, pose.pose.position.y = dx * i / (n - 1), dy * i / (n - 1)
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            sent = client.send_goal_async(FollowPath.Goal(
                path=path, controller_id="FollowPath", goal_checker_id="general_goal_checker",
                progress_checker_id="progress_checker"))
            while not sent.done():
                rclpy.spin_once(base, timeout_sec=0.05)
            done = sent.result().get_result_async()
            begin = time.monotonic()
            while not done.done() and time.monotonic() - begin < args.timeout:
                rclpy.spin_once(base, timeout_sec=0.05)
            if not done.done():
                sent.result().cancel_goal_async()
            status = done.result().status if done.done() else None
            results.append({
                "goal": name,
                "result": {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                           GoalStatus.STATUS_ABORTED: "ABORTED", None: "TIMEOUT"}.get(status, str(status)),
                "seconds": round(time.monotonic() - begin, 1),
                "final_error_m": round(math.hypot(base.x - dx, base.y - dy), 3),
                "final_yaw_deg": round(math.degrees(base.th), 1),
                "strafe_stops": owner.stops,
                "peak_vy": {k.strip("/"): round(v, 3) for k, v in base.peaks.items()},
            })
            stop = time.monotonic() + 1.5
            while time.monotonic() < stop:
                rclpy.spin_once(base, timeout_sec=0.05)
    finally:
        for proc in procs:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in procs:
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(5)
        base.destroy_node()
        rclpy.try_shutdown()

    model = mppi["motion_model"]
    problems = []
    for row in results:
        peaks = row["peak_vy"]
        if row["result"] != "SUCCEEDED":
            problems.append(f"{row['goal']}: {row['result']}")
        if row["strafe_stops"]:
            problems.append(f"{row['goal']}: CommandOwner stopped {row['strafe_stops']} strafe commands")
        if model == "DiffDrive" or not strafe:
            if any(peaks.values()):
                problems.append(f"{row['goal']}: vy must stay 0, got {peaks}")
        elif peaks.get("cmd_vel_nav", 0) > 0.05 and peaks.get("cmd_vel_smoothed", 0) < 0.5 * min(
                peaks["cmd_vel_nav"], smoother["max_velocity"][1]):
            problems.append(f"{row['goal']}: velocity_smoother strips MPPI vy {peaks}")
    print(json.dumps({
        "motion_model": model,
        "allow_strafe": strafe,
        "commandowner_path": "shaped (traversability safety)" if args.shaped else "collision-checked",
        "mppi_vy_max": mppi["vy_max"],
        "smoother_y": [smoother[k][1] for k in ("max_velocity", "min_velocity", "max_accel", "max_decel")],
        "goals": results,
        "problems": problems,
        "ok": not problems,
        "logs": str(work),
    }, indent=2))
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
