"""Run the real bt_navigator against fake Nav2 servers and check what a stuck robot does, and when.

Needs a sourced workspace and an unused, nonzero ROS_DOMAIN_ID. No driver, no velocity topic.
"""
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath, NavigateToPose, Spin, Wait
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformBroadcaster

ROOT = Path(__file__).resolve().parents[1]
STUCK_S = 0.5  # stands in for movement_time_allowance


def scenario(code, failures, blocked=(), succeeds=True, drive_s=STUCK_S, late=(), blocked_code=ComputePathToPose.Result.NO_VALID_PATH):
    """Return actions requested after the controller fails `failures` times with `code`.

    blocked: numbers of the planner requests without a path, which end with blocked_code. drive_s: how long the controller drives.
    late: numbers of the planner requests that a busy computer only accepts after 0.7 s."""
    node, events, plans, asked = rclpy.create_node("recovery_check"), [], [], []
    group = ReentrantCallbackGroup()

    def follow(handle):
        count = sum(name == "follow" for name, _ in events)
        events.append(("follow", time.monotonic()))
        result = FollowPath.Result()
        time.sleep(drive_s)
        if count < failures:
            result.error_code = code
            handle.abort()
        else:
            handle.succeed()
        return result

    def path(handle):
        result = ComputePathToPose.Result()
        plans.append(time.monotonic())
        if len(plans) in blocked:
            result.error_code = blocked_code
            handle.abort()
            return result
        result.path.header.frame_id = "map"
        result.path.poses = [PoseStamped(), handle.request.goal]
        handle.succeed()
        return result

    def accept(_):
        asked.append(time.monotonic())
        if len(asked) in late:
            time.sleep(0.7)
        return GoalResponse.ACCEPT

    def action(kind, name):
        def execute(handle):
            events.append((name, time.monotonic()))
            handle.succeed()
            return kind.Result()
        return ActionServer(node, kind, name, execute, callback_group=group)

    def clear(name):
        def execute(_, response):
            events.append((f"clear_{name}", time.monotonic()))
            return response
        return node.create_service(ClearEntireCostmap, f"{name}_costmap/clear_entirely_{name}_costmap", execute,
                                   callback_group=group)

    keep = [ActionServer(node, FollowPath, "follow_path", follow, callback_group=group),
            ActionServer(node, ComputePathToPose, "compute_path_to_pose", path, goal_callback=accept, callback_group=group),
            action(BackUp, "backup"), action(Wait, "wait"), action(Spin, "spin"), clear("local"), clear("global")]
    tf, odom = TransformBroadcaster(node), node.create_publisher(Odometry, "/odom", 10)

    def tick():
        frames = []
        for parent, child in (("map", "odom"), ("odom", "base_footprint")):
            t = TransformStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id, t.transform.rotation.w = parent, child, 1.0
            frames.append(t)
        tf.sendTransform(frames)
        odom.publish(Odometry())

    node.create_timer(0.05, tick, callback_group=group)
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)

    def wait(future, seconds=15.0):
        executor.spin_until_future_complete(future, seconds)
        assert future.done(), "timeout"
        return future.result()

    with tempfile.TemporaryDirectory() as directory:
        params = yaml.safe_load((ROOT / "config/nav2_mecanum.yaml").read_text())["bt_navigator"]
        params["ros__parameters"].update(
            navigators=["navigate_to_pose"],
            default_nav_to_pose_bt_xml=str(ROOT / "config/navigate_with_backoff.xml"))
        config = Path(directory) / "bt.yaml"
        config.write_text(yaml.safe_dump({"bt_navigator": params}))
        process = subprocess.Popen(["/opt/ros/jazzy/lib/nav2_bt_navigator/bt_navigator", "--ros-args",
                                    "--params-file", str(config), "--log-level", "error"])
        try:
            change = node.create_client(ChangeState, "/bt_navigator/change_state")
            assert change.wait_for_service(15.0)
            for transition in (1, 3):
                request = ChangeState.Request()
                request.transition.id = transition
                assert wait(change.call_async(request)).success
            client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
            assert client.wait_for_server(10.0)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id, goal.pose.pose.position.x, goal.pose.pose.orientation.w = "map", 2.0, 1.0
            handle = wait(client.send_goal_async(goal))
            assert handle.accepted
            outcome = wait(handle.get_result_async(), 40.0)
        finally:
            process.terminate()
            process.wait(5)
    executor.shutdown()
    node.destroy_node()
    del keep
    assert (outcome.status == GoalStatus.STATUS_SUCCEEDED) is succeeds, outcome
    start = events[0][1]
    print(code, [(name, round(at - start, 1)) for name, at in events], flush=True)
    return [name for name, _ in events]


if __name__ == "__main__":
    if int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0:
        raise SystemExit("Use an unused ROS_DOMAIN_ID")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    rclpy.init()
    stuck = scenario(FollowPath.Result.FAILED_TO_MAKE_PROGRESS, 4)
    assert stuck == ["follow", "backup", "follow", "clear_local", "clear_global", "follow", "wait",
                     "follow", "backup", "follow"], stuck
    blocked = scenario(FollowPath.Result.NO_VALID_CONTROL, 2)
    assert blocked == ["follow", "clear_local", "follow", "backup", "follow"], blocked
    many = scenario(FollowPath.Result.FAILED_TO_MAKE_PROGRESS, 9)  # 6 used to end the drive as failed
    assert many.count("follow") == 10, many
    # Somebody closes the way while the robot drives: it goes on along the last path and nothing interrupts it.
    closed = scenario(0, 0, blocked=(4, 5), drive_s=9.0)
    assert closed == ["follow"], closed
    # A busy computer answers late, the localisation has a gap, or somebody stands on the goal or right at the robot: none of
    # these is a reason to report a drive as failed that goes well.
    late = scenario(0, 0, late=(3, 5), drive_s=8.0)
    assert late == ["follow"], late
    for code in (ComputePathToPose.Result.TF_ERROR, ComputePathToPose.Result.START_OCCUPIED, ComputePathToPose.Result.GOAL_OCCUPIED):
        gap = scenario(0, 0, blocked=(3, 4), drive_s=8.0, blocked_code=code)
        assert gap == ["follow"], (code, gap)
    for code in (FollowPath.Result.TF_ERROR, FollowPath.Result.INVALID_PATH, FollowPath.Result.CONTROLLER_TIMED_OUT):
        again = scenario(code, 1)
        assert again == ["follow", "clear_local", "follow"], (code, again)
    # No way from the start: say so soon.
    nowhere = scenario(0, 0, blocked=range(1, 99), succeeds=False)
    assert "follow" not in nowhere and nowhere.count("clear_global") == 5, nowhere
    rclpy.shutdown()
    print("Recovery order OK")
    sys.exit(0)
