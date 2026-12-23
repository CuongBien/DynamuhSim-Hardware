#!/usr/bin/env python3
"""Run one confirmed half-metre trial and report ROS measurements as JSON."""

import argparse
import json
import math
import time
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.qos import ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from unique_identifier_msgs.msg import UUID

MOTOR_TOPIC = "/dynamuhsim/cmd_vel"
SMOOTHED_TOPIC = "/e062/smoothed_cmd_vel"
COLLISION_TOPIC = "/e062/collision_cmd_vel"
DISTANCE = 0.50
BACKUP = 0.30  # navigate_with_backoff.xml


def planar_pose(transform):
    translation, rotation = transform.translation, transform.rotation
    return translation.x, translation.y, 2.0 * math.atan2(rotation.z, rotation.w)


def stationary(twist):
    return math.hypot(twist.linear.x, twist.linear.y) < 0.01 and abs(twist.angular.z) < 0.02


def zero_command(twist):
    return twist.linear.x == twist.linear.y == twist.angular.z == 0.0


def run_trial(node, pwm45):
    max_vx, max_vy, max_wz, threshold = (0.45, 0.15, 0.35, 0.04) if pwm45 else (0.10, 0.05, 0.35, 0.0)
    max_reverse = 0.15 if pwm45 else 0.10
    max_speed = 0.38 if pwm45 else 0.12
    tf = Buffer()
    listener = TransformListener(tf, node)
    planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    navigator = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    cancel_service = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
    bridge_parameters = node.create_client(GetParameters, "/cmd_vel_bridge/get_parameters")
    data = {"feedback": None, "distance_odom": 0.0, "along_max": 0.0, "peak_vx": 0.0,
            "peak_smoothed_vx": 0.0, "peak_odom_speed": 0.0, "esp32_stop_reasons": set(),
            "peak_vy": 0.0, "lateral_limit": 0.0,
            "angular_reversals": 0, "angular_sign": 0, "last_log": 0.0}

    def motor_sample(msg):
        data["command"] = msg
        data["command_at"] = time.monotonic()
        data["peak_vx"] = max(data["peak_vx"], abs(msg.linear.x))
        data["peak_vy"] = max(data["peak_vy"], abs(msg.linear.y))
        sign = int(math.copysign(1, msg.angular.z)) if abs(msg.angular.z) >= 0.08 else 0
        if sign and data["angular_sign"] and sign != data["angular_sign"]:
            data["angular_reversals"] += 1
        if sign:
            data["angular_sign"] = sign
        if not (-max_reverse - 1e-6 <= msg.linear.x <= max_vx + 1e-6 and abs(msg.linear.y) <= data["lateral_limit"] + 1e-6
                and abs(msg.angular.z) <= max_wz + 1e-6):
            data["invalid_command"] = True

    def smoothed_sample(msg):
        data["peak_smoothed_vx"] = max(data["peak_smoothed_vx"], msg.linear.x)

    def odom_sample(msg):
        point = msg.pose.pose.position
        if "last_odom" in data:
            previous = data["last_odom"]
            data["distance_odom"] += math.hypot(point.x - previous.x, point.y - previous.y)
        data["last_odom"] = point
        data["odom_twist"] = msg.twist.twist
        data["odom_at"] = time.monotonic()
        speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        data["peak_odom_speed"] = max(data["peak_odom_speed"], speed)

    def diagnostic_sample(msg):
        for status in msg.status:
            if status.name == "dynamuhsim_base":
                data["diagnostics"] = {value.key: value.value for value in status.values}
                data["diagnostics_at"] = time.monotonic()
                reason = data["diagnostics"].get("stop_reason")
                if reason:
                    data["esp32_stop_reasons"].add(reason)
                pwm = {value.key: int(value.value) for value in status.values
                       if value.key.startswith("applied_pwm_") and value.value.lstrip("-").isdigit()}
                if pwm:
                    data["applied_pwm"] = pwm
                    data["peak_pwm"] = max(data.get("peak_pwm", 0), *(abs(value) for value in pwm.values()))

    def path_sample(msg):
        data["last_plan_size"] = len(msg.poses)

    def wait(condition, seconds, error):
        deadline = time.monotonic() + seconds
        while not condition() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not condition():
            raise RuntimeError(error)

    def resolve(future, seconds, error):
        wait(future.done, seconds, error)
        return future.result()

    def publishers(topic):
        return [endpoint.node_name for endpoint in node.get_publishers_info_by_topic(topic)]

    def fresh():
        now = time.monotonic()
        return (now - data.get("command_at", 0.0) < 0.35
                and now - data.get("odom_at", 0.0) < 0.40
                and now - data.get("diagnostics_at", 0.0) < 2.5)

    def check_topology():
        motor_publishers = node.get_publishers_info_by_topic(MOTOR_TOPIC)
        base = node.get_subscriptions_info_by_topic(MOTOR_TOPIC)
        return (len(motor_publishers) == 1 and motor_publishers[0].node_name == "cmd_vel_bridge"
                and motor_publishers[0].topic_type == "geometry_msgs/msg/Twist"
                and motor_publishers[0].qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                and any(each.node_name == "dynamuhsim_base" and each.node_namespace == "/dynamuhsim"
                        and each.topic_type == "geometry_msgs/msg/Twist"
                        and each.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for each in base)
                and set(publishers("/e062/controller_cmd_vel")) == {"controller_server", "behavior_server"}
                and publishers(SMOOTHED_TOPIC) == ["velocity_smoother"]
                and publishers(COLLISION_TOPIC) == ["collision_monitor"]
                and not publishers("/cmd_vel"))

    node.create_subscription(Twist, MOTOR_TOPIC, motor_sample, qos_profile_sensor_data)
    node.create_subscription(Twist, SMOOTHED_TOPIC, smoothed_sample, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/wheel/odom", odom_sample, 10)
    node.create_subscription(Path, "/plan", path_sample, 10)
    node.create_subscription(DiagnosticArray, "/dynamuhsim/diagnostics",
                             diagnostic_sample, qos_profile_sensor_data)
    wait(lambda: planner.server_is_ready() and navigator.server_is_ready()
         and cancel_service.service_is_ready() and bridge_parameters.service_is_ready()
         and check_topology() and fresh()
         and {"command", "odom_twist", "diagnostics"} <= data.keys()
         and tf.can_transform("map", "base_footprint", Time()), 10.0,
         "Preflight failed: check AMCL TF, active Nav2, ESP32 and velocity publishers.")
    settings = resolve(bridge_parameters.call_async(GetParameters.Request(
        names=["max_vx", "max_vy", "max_wz", "forward_step_threshold", "allow_strafe"])),
        2.0, "Preflight failed: bridge parameters unavailable.")
    speed, lateral, yaw, step, strafe = settings.values
    if ((speed.double_value, lateral.double_value, yaw.double_value, step.double_value)
            != (max_vx, max_vy, max_wz, threshold)):
        raise RuntimeError("Preflight failed: launch profile and trial option do not match.")
    # The launch drive_mode decides whether lateral commands are part of this trial.
    data["lateral_limit"] = max_vy if strafe.bool_value else 0.0
    diagnostics = data["diagnostics"]
    if (not zero_command(data["command"]) or not stationary(data["odom_twist"])
            or diagnostics.get("agent_connected") != "true"
            or diagnostics.get("motor_enabled") != "true"
            or diagnostics.get("stop_reason") != "ZERO_CMD"
            or data.get("invalid_command")):
        raise RuntimeError("Preflight failed: base must be connected, enabled and at ZERO_CMD.")

    x, y, heading = planar_pose(tf.lookup_transform("map", "base_footprint", Time()).transform)
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x = x + DISTANCE * math.cos(heading)
    goal.pose.position.y = y + DISTANCE * math.sin(heading)
    goal.pose.orientation.z = math.sin(heading / 2.0)
    goal.pose.orientation.w = math.cos(heading / 2.0)
    preflight = resolve(planner.send_goal_async(ComputePathToPose.Goal(goal=goal, planner_id="GridBased")),
                        5.0, "Planner did not accept the preview.")
    if not preflight.accepted:
        raise RuntimeError("Planner rejected the preview.")
    plan = resolve(preflight.get_result_async(), 6.0, "Planner did not finish the preview.")
    points = [pose.pose.position for pose in plan.result.path.poses]
    length = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(points, points[1:]))
    if (plan.status != GoalStatus.STATUS_SUCCEEDED or len(points) < 2 or not 0.35 <= length <= 0.70
            or any(abs((p.y - y) * math.cos(heading) - (p.x - x) * math.sin(heading)) > 0.12
                   for p in points)
            or math.hypot(points[-1].x - goal.pose.position.x, points[-1].y - goal.pose.position.y) > 0.06):
        raise RuntimeError("Preflight failed: planner did not find a short, approximately straight path.")
    if not check_topology() or not fresh() or not zero_command(data["command"]) or not stationary(data["odom_twist"]):
        raise RuntimeError("Preflight failed: velocity publishers or stationary state changed.")
    print(f"Preflight passed. Path {length:.2f} m. Sending one NavigateToPose goal.", flush=True)

    def feedback(message):
        state = message.feedback
        data["feedback"] = state
        point = state.current_pose.pose.position
        along = (point.x - x) * math.cos(heading) + (point.y - y) * math.sin(heading)
        data["along_max"] = max(data["along_max"], along)
        now = time.monotonic()
        if now - data["last_log"] > 0.5:
            print(f"remaining={state.distance_remaining:.3f} m, "
                  f"peak_smoothed_vx={data['peak_smoothed_vx']:.3f}, "
                  f"cmd_vx={data['command'].linear.x:.3f}, "
                  f"odom_vx={data['odom_twist'].linear.x:.3f}, recoveries={state.number_of_recoveries}",
                  flush=True)
            data["last_log"] = now

    data["distance_odom"] = 0.0
    goal_id = UUID(uuid=list(uuid4().bytes))
    pending = navigator.send_goal_async(NavigateToPose.Goal(pose=goal), feedback_callback=feedback,
                                        goal_uuid=goal_id)
    try:
        handle = resolve(pending, 5.0, "NavigateToPose did not acknowledge the goal.")
    except (KeyboardInterrupt, RuntimeError) as error:
        cancel = CancelGoal.Request()
        cancel.goal_info.goal_id = goal_id
        resolve(cancel_service.call_async(cancel), 2.0, "Cannot cancel the unacknowledged goal. Use the motor cutoff.")
        raise RuntimeError("Canceled while waiting for goal acknowledgement.") from error
    if not handle.accepted:
        raise RuntimeError("NavigateToPose rejected the goal.")
    result_future = handle.get_result_async()
    interruption = None
    last_graph_check = time.monotonic()

    def travel_limit():
        # Each recovery may back off once and cover that distance again.
        recoveries = data["feedback"].number_of_recoveries if data["feedback"] else 0
        return 0.58 + 2 * BACKUP * recoveries

    def completed_or_unsafe():
        nonlocal interruption, last_graph_check
        if result_future.done():
            return True
        if data.get("invalid_command"):
            interruption = "Velocity outside trial limits."
        elif data["peak_odom_speed"] > max_speed:
            interruption = f"Measured speed exceeded {max_speed:.2f} m/s."
        elif pwm45 and data["distance_odom"] > travel_limit():
            interruption = f"Wheel odometry exceeded the {travel_limit():.2f} m travel limit."
        elif not fresh():
            interruption = "Velocity, wheel odometry or diagnostics stopped arriving."
        elif time.monotonic() - last_graph_check >= 0.25:
            last_graph_check = time.monotonic()
            if not check_topology():
                interruption = "Velocity topic ownership changed."
        return interruption is not None

    try:
        wait(completed_or_unsafe, 60.0, "Trial exceeded 60 s.")
    except (KeyboardInterrupt, RuntimeError) as error:
        interruption = "Operator canceled." if isinstance(error, KeyboardInterrupt) else str(error)
    if interruption and not result_future.done():
        handle.cancel_goal_async()
    outcome = resolve(result_future, 4.0, "Action did not report a terminal state. Use the motor cutoff.")
    stop_window = time.monotonic() + 3.0
    stopped = False
    settled_since = None
    while time.monotonic() < stop_window:
        rclpy.spin_once(node, timeout_sec=0.05)
        if fresh() and zero_command(data["command"]) and stationary(data["odom_twist"]):
            now = time.monotonic()
            if settled_since is None:
                settled_since = now
            elif now - settled_since >= 0.5:
                stopped = True
                break
        else:
            settled_since = None
    if not stopped:
        print("Stop not verified. Use the motor cutoff.", flush=True)
    final_x, final_y, final_yaw = planar_pose(
        tf.lookup_transform("map", "base_footprint", Time()).transform
    )
    error_message = interruption or outcome.result.error_msg
    if not error_message and outcome.result.error_code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS:
        if data["peak_vx"] == 0.0:
            error_message = "No forward command reached the motor topic."
        elif data.get("peak_pwm") == 0:
            error_message = "Forward commands were published, but no applied PWM was sampled."
        else:
            error_message = "Wheel odometry did not show enough progress."
    elif not error_message and outcome.result.error_code == FollowPath.Result.NO_VALID_CONTROL:
        error_message = "MPPI could not produce a valid command. Check the local costmap."
    report = {
        "goal_status": {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                        GoalStatus.STATUS_CANCELED: "CANCELED"}.get(outcome.status, "FAILED"),
        "error_code": outcome.result.error_code,
        "error_message": error_message or None,
        "distance_odom_m": round(data["distance_odom"], 3),
        "position_error_map_m": round(math.hypot(final_x - goal.pose.position.x,
                                                final_y - goal.pose.position.y), 3),
        "heading_error_map_deg": round(math.degrees(math.remainder(final_yaw - heading, math.tau)), 1),
        "maximum_forward_overshoot_map_m": round(max(0.0, data["along_max"] - DISTANCE), 3),
        "angular_command_reversals": data["angular_reversals"],
        "recoveries": data["feedback"].number_of_recoveries if data["feedback"] else None,
        "planned_poses": data.get("last_plan_size"),
        "peak_smoothed_command_mps": round(data["peak_smoothed_vx"], 3),
        "peak_forward_command_mps": round(data["peak_vx"], 3),
        "drive_mode": "mecanum" if strafe.bool_value else "diff_drive",
        "peak_lateral_command_mps": round(data["peak_vy"], 3),
        "peak_odom_speed_mps": round(data["peak_odom_speed"], 3),
        "peak_abs_applied_pwm": data.get("peak_pwm"),
        "final_applied_pwm": data.get("applied_pwm"),
        "esp32_stop_reasons": sorted(data["esp32_stop_reasons"]),
        "command_and_encoders_stopped": stopped,
    }
    print(json.dumps(report, indent=2), flush=True)
    del listener
    return 0 if report["goal_status"] == "SUCCEEDED" and stopped and not interruption else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirmed", action="store_true",
                        help="Operator confirms clear lane, AMCL alignment and motor cutoff.")
    parser.add_argument("--pwm45", action="store_true", default=True,
                        help="Match drive_profile:=pwm45 (default).")
    parser.add_argument("--limited", action="store_true",
                        help="Match drive_profile:=limited instead of pwm45.")
    args = parser.parse_args()
    if not args.confirmed:
        parser.error("Confirm the physical test conditions before using --confirmed.")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("first_navigation_trial")
    try:
        return run_trial(node, not args.limited)
    except RuntimeError as error:
        print(error, flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
