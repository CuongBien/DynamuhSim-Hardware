"""Keep two CPU cores of the Jetson for driving, so that YOLO and the forecast cannot delay the controller.

MPPI needs its answer every 50 ms. With the vision nodes on the same cores one step took up to 23 ms instead of 11.
No root needed. Switch it off with: export DYNAMUHSIM_PIN_CORES=0
"""

import os
from pathlib import Path

DRIVING, REST = {4, 5}, {0, 1, 2, 3}
# What turns sensors into wheel speeds. Everything else, Nav2's planner and AMCL included, stays off their cores.
CONTROL = ("controller_server", "velocity_smoother", "collision_monitor", "cmd_mux_node.py", "cmd_vel_bridge_node.py", "micro_ros_agent",
           "ekf_node", "mecanum_odom_node.py", "adaptive_odometry_node.py", "odometry_supervisor_node.py", "sllidar_node",
           "ydlidar_ros2_driver_node")


def cores_for(command):
    """Cores of a process, from its command line. None leaves it alone."""
    if os.environ.get("DYNAMUHSIM_PIN_CORES", "1") == "0" or not DRIVING | REST <= os.sched_getaffinity(0):
        return None
    names = {Path(part).name for part in command[:3]}
    return DRIVING if names & set(CONTROL) else REST


def pin(pid, cores):
    """All threads the process has now. Threads it starts later inherit the cores."""
    try:
        for task in os.listdir(f"/proc/{pid}/task"):
            os.sched_setaffinity(int(task), cores)
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return False
    return True


def pin_cores():
    """Launch actions that assign every process of this launch, those of Nav2 too."""
    from launch.actions import OpaqueFunction, RegisterEventHandler, TimerAction
    from launch.event_handlers import OnProcessStart

    def started(event, _context):
        cores = cores_for(event.cmd)
        if cores is None:
            return None
        pin(event.pid, cores)
        # Again when it is up: a thread started between listing and assigning would keep all cores.
        return [TimerAction(period=5.0, actions=[OpaqueFunction(function=lambda _: pin(event.pid, cores) and None)])]
    return [RegisterEventHandler(OnProcessStart(on_start=started))]
