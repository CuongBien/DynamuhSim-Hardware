#!/usr/bin/env python3
"""Send RViz preview goals to the Nav2 planner."""

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class PlannerGoal(Node):
    def __init__(self):
        super().__init__("planner_goal")
        self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.create_subscription(PoseStamped, "/e06/planner_goal", self.on_goal, 10)
        self.pending = False

    def on_goal(self, pose):
        if self.pending:
            self.get_logger().warn("A path request is still running.")
            return
        if not self.planner.server_is_ready():
            self.get_logger().warn("Planner is starting. Select the goal again when it is active.")
            return
        goal = ComputePathToPose.Goal(goal=pose, planner_id="GridBased", use_start=False)
        self.pending = True
        future = self.planner.send_goal_async(goal)
        future.add_done_callback(self.on_acknowledged)

    def on_acknowledged(self, future):
        try:
            goal = future.result()
        except Exception as error:
            self.pending = False
            self.get_logger().error(f"Could not send planner goal: {error}")
            return
        if not goal.accepted:
            self.pending = False
            self.get_logger().warn("Planner rejected the goal. Check its lifecycle state.")
            return
        goal.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        self.pending = False
        try:
            outcome = future.result()
        except Exception as error:
            self.get_logger().error(f"Could not read planner result: {error}")
            return
        result = outcome.result
        if outcome.status == GoalStatus.STATUS_SUCCEEDED and result.path.poses:
            self.get_logger().info(f"Path computed with {len(result.path.poses)} poses.")
        else:
            self.get_logger().warn(f"Path unavailable (code {result.error_code}): {result.error_msg}")


def main():
    rclpy.init()
    node = PlannerGoal()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
