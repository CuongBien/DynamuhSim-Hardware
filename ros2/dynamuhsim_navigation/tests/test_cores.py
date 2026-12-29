import os
import subprocess
import sys
import time

import pytest

from dynamuhsim_control import cores

six = pytest.mark.skipif(not cores.DRIVING | cores.REST <= os.sched_getaffinity(0), reason="needs the six cores of the Jetson")


@six
def test_driving_and_vision_never_share_a_core(monkeypatch):
    monkeypatch.delenv("DYNAMUHSIM_PIN_CORES", raising=False)
    assert not cores.DRIVING & cores.REST
    assert cores.cores_for(["/opt/ros/jazzy/lib/nav2_controller/controller_server", "--ros-args"]) == cores.DRIVING
    assert cores.cores_for(["/usr/bin/python3", "/ws/lib/dynamuhsim_navigation/cmd_mux_node.py"]) == cores.DRIVING
    for heavy in ("human_detector_node", "social_stgcnn", "realsense2_camera_node", "planner_server", "rviz2"):
        assert cores.cores_for([f"/ws/lib/{heavy}"]) == cores.REST
    monkeypatch.setenv("DYNAMUHSIM_PIN_CORES", "0")
    assert cores.cores_for(["controller_server"]) is None


@six
def test_every_thread_of_a_running_process_is_moved():
    code = "import threading,time\nfor _ in range(3): threading.Thread(target=time.sleep,args=(20,),daemon=True).start()\ntime.sleep(20)"
    process = subprocess.Popen([sys.executable, "-c", code])
    try:
        for _ in range(100):
            if len(os.listdir(f"/proc/{process.pid}/task")) == 4:
                break
            time.sleep(.05)
        assert cores.pin(process.pid, cores.DRIVING)
        tasks = os.listdir(f"/proc/{process.pid}/task")
        assert len(tasks) == 4 and all(os.sched_getaffinity(int(t)) == cores.DRIVING for t in tasks)
    finally:
        process.kill()
        process.wait()
    assert not cores.pin(process.pid, cores.DRIVING)  # a process that is gone is no error


@six
def test_launch_assigns_the_processes_it_starts(tmp_path, monkeypatch):
    launch = pytest.importorskip("launch")
    from launch.actions import ExecuteProcess, OpaqueFunction, Shutdown, TimerAction

    monkeypatch.delenv("DYNAMUHSIM_PIN_CORES", raising=False)
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    names, seen = ("controller_server", "human_detector_node"), {}
    for name in names:
        path = tmp_path / name
        path.write_text("#!/bin/sh\nexec sleep 20\n")
        path.chmod(0o755)
    nodes = [ExecuteProcess(cmd=[str(tmp_path / name)]) for name in names]

    def look(_context):
        for name, node in zip(names, nodes):
            seen[name] = os.sched_getaffinity(node.process_details["pid"])
    service = launch.LaunchService(argv=[])
    service.include_launch_description(launch.LaunchDescription([
        *cores.pin_cores(), *nodes, TimerAction(period=1.5, actions=[OpaqueFunction(function=look), Shutdown()])]))
    service.run()
    assert seen == {"controller_server": cores.DRIVING, "human_detector_node": cores.REST}
