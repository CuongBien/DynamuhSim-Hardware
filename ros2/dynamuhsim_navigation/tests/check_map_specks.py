#!/usr/bin/env python3
"""Cells of the saved map under the robot must not lock it. Real controller_server, MPPI and costmap, simulated wheels.

Mapping while somebody walks leaves single occupied cells in the corridor, and the static layer never clears them.
Run on an unused domain with the workspace sourced: ROS_DOMAIN_ID=<free> python3 tests/check_map_specks.py
"""
import math
import os
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

ROOT = Path(__file__).resolve().parents[1]
RES, SPECKS = 0.03, ((0.02, 0.0), (0.10, 0.08), (-0.08, -0.05))  # metres, inside the footprint at the start


def parameters(clear):
    config = yaml.safe_load((ROOT / "config/nav2_mecanum.yaml").read_text())
    local = config["local_costmap"]["local_costmap"]["ros__parameters"]
    overlay = yaml.safe_load((ROOT / "config/traversability_costmap.yaml").read_text())
    local.update(overlay["local_costmap"]["local_costmap"]["ros__parameters"])
    # No sensors here. The saved map is what is being tested.
    local["plugins"] = ["static_layer", "traversability_layer", "inflation_layer"]
    local["traversability_layer"]["clear_footprint"] = clear
    return {k: config[k] for k in ("controller_server", "local_costmap")}


def drive(clear):
    """Follow a straight path of 1.5 m from a pose with specks under the robot: (succeeded, metres driven)."""
    rclpy.init()
    node = rclpy.create_node("speck_check")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    world = OccupancyGrid()
    world.header.frame_id, world.info.resolution = "map", RES
    world.info.width, world.info.height = 200, 100
    world.info.origin.position.x, world.info.origin.position.y = -2.0, -1.5
    world.info.origin.orientation.w = 1.0
    cells = np.zeros((100, 200), np.int8)
    for x, y in SPECKS:
        cells[int((y + 1.5) / RES), int((x + 2.0) / RES)] = 100
    world.data = cells.ravel().tolist()
    maps = node.create_publisher(OccupancyGrid, "map", latched)
    odom = node.create_publisher(Odometry, "odom", 10)
    moving, still = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    pose, command, heard = np.zeros(3), np.zeros(3), [0.0]

    def on_command(msg):
        command[:] = msg.linear.x, msg.linear.y, msg.angular.z
        heard[0] = time.monotonic()

    def frame(parent, child):
        out = TransformStamped()
        out.header.stamp, out.header.frame_id, out.child_frame_id = node.get_clock().now().to_msg(), parent, child
        out.transform.rotation.w = 1.0
        return out

    def step():
        v = command if time.monotonic() - heard[0] < 0.3 else np.zeros(3)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose[:] += np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]) * 0.02
        t = frame("odom", "base_footprint")
        t.transform.translation.x, t.transform.translation.y = pose[0], pose[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        moving.sendTransform(t)
        o = Odometry()
        o.header, o.child_frame_id = t.header, "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = pose[0], pose[1]
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = map(float, v)
        odom.publish(o)

    node.create_subscription(Twist, "cmd_vel", on_command, 10)
    node.create_timer(0.02, step)
    still.sendTransform([frame("map", "odom"), frame("base_footprint", "base_link")])
    maps.publish(world)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    def wait(future, seconds):
        end = time.monotonic() + seconds
        while not future.done():
            assert time.monotonic() < end, "no answer from controller_server"
            time.sleep(0.02)
        return future.result()

    with tempfile.TemporaryDirectory() as folder:
        file, log = Path(folder) / "p.yaml", Path(folder) / "log"
        file.write_text(yaml.safe_dump(parameters(clear)))
        with log.open("w") as out:
            server = subprocess.Popen(
                ["ros2", "run", "nav2_controller", "controller_server", "--ros-args", "--params-file", str(file)],
                stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            state = node.create_client(ChangeState, "controller_server/change_state")
            assert state.wait_for_service(20), log.read_text()
            for transition in (1, 3):  # configure, activate
                request = ChangeState.Request()
                request.transition.id = transition
                assert wait(state.call_async(request), 30).success, log.read_text()[-3000:]
            time.sleep(1.0)
            client = ActionClient(node, FollowPath, "follow_path")
            assert client.wait_for_server(10)
            goal = FollowPath.Goal(controller_id="FollowPath", goal_checker_id="", path=NavPath())
            goal.path.header.frame_id, goal.path.header.stamp = "map", node.get_clock().now().to_msg()
            for x in np.arange(0, 1.51, 0.05):
                p = PoseStamped(header=goal.path.header)
                p.pose.position.x, p.pose.orientation.w = float(x), 1.0
                goal.path.poses.append(p)
            result = wait(wait(client.send_goal_async(goal), 10).get_result_async(), 40)
            print("clear_footprint", clear, "status", result.status, "error", result.result.error_code,
                  "driven %.2f m" % np.hypot(*pose[:2]), flush=True)
            return result.status == GoalStatus.STATUS_SUCCEEDED, float(np.hypot(*pose[:2]))
        finally:
            os.killpg(server.pid, signal.SIGINT)
            try:
                server.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    assert os.environ.get("ROS_DOMAIN_ID", "0") != "0", "choose an unused nonzero ROS_DOMAIN_ID"
    done, metres = drive(False)
    assert not done and metres < 0.1, "the specks no longer lock the robot without clear_footprint: this check proves nothing"
    done, metres = drive(True)
    assert done and metres > 1.2, "specks of the saved map still stop the robot"
    print("Map specks OK")
