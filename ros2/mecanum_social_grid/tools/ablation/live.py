"""One recorded run through the robot's own LiDAR tracker and fusion again, with ros2 bag play --clock in real time.

fusion.py is offline and always gives the same answer. Here threads and DDS decide the order of the messages, as on the
robot, so several passes show how much a result moves by itself. Only sensor topics are played, nothing can drive.
"""

import os
from pathlib import Path
import shlex
import signal
import subprocess
import time

import yaml

SCAN, TRACKED, HUMANS, FUSED = "/scan", "/perception/tracked_objects", "/perception/human_detections", "/perception/fused_objects"
PLAYED = ("/tf", "/tf_static", SCAN, HUMANS)
NODES = ("dynamic_perception_node", "sensor_fusion_node")
START_S, MATCH_S, END_S = 20, .5, 1.0  # to find each other, to finish that everywhere, and for the last messages to arrive
LATE_S, TRIES = .6, 4  # first output this long after the first sensor message: the nodes were not connected yet


def workspace_of(perception):
    """Installed workspace with the perception nodes, built from this checkout and not older than its sources."""
    root = Path(os.environ.get("DYNAMUHSIM_WS", Path.home() / "dynamuhsim_ros2_ws"))
    build, perception = root / "build/dynamuhsim_perception", Path(perception)
    try:
        home = next(line.split("=", 1)[1] for line in (build / "CMakeCache.txt").read_text().splitlines()
                    if line.startswith("CMAKE_HOME_DIRECTORY"))
        built = min((build / name).stat().st_mtime for name in NODES)
    except (OSError, StopIteration):
        raise ValueError(f"{root} chưa có tracker và fusion. Chạy setup_social.sh với đúng DYNAMUHSIM_WS") from None
    if Path(home).resolve() != perception.resolve():
        raise ValueError(f"{root} được build từ {home}, không phải repo này. Đặt lại DYNAMUHSIM_WS")
    changed = [p.name for folder in ("src", "include") for p in sorted((perception / folder).rglob("*"))
               if p.is_file() and p.stat().st_mtime > built]
    if changed:
        raise ValueError(f"{', '.join(changed)} mới hơn bản đã build trong {root}. Chạy lại setup_social.sh")
    return root


def start(command, log):
    return subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(processes):
    for sent in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        for process in processes:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, sent)
                except ProcessLookupError:
                    pass
        until = time.monotonic() + 5
        while time.monotonic() < until and any(p.poll() is None for p in processes):
            time.sleep(.02)


def play(bag, root, params, folder):
    """Returns ([(receive ns on the clock of the bag, serialized FusedObjectArray)], number of tracker messages)."""
    import rclpy
    from dynamuhsim_perception_msgs.msg import FusedObjectArray, TrackedObjectArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosbag2_interfaces.srv import Resume
    from rosgraph_msgs.msg import Clock

    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    # Bags of synthetic runs carry no QoS, and late subscribers need the static transforms.
    latched = {"history": "keep_last", "depth": 100, "reliability": "reliable", "durability": "transient_local"}
    (folder / "qos.yaml").write_text(yaml.safe_dump({"/tf_static": latched}))
    rclpy.init(args=[])
    node = rclpy.create_node("ablation_live")
    fused, tracked, at, processes = [], [0], [None], []

    def clock(msg):
        at[0] = msg.clock.sec * 10**9 + msg.clock.nanosec, time.perf_counter_ns()

    def receive(data):
        if at[0] is not None:
            fused.append((at[0][0] + time.perf_counter_ns() - at[0][1], bytes(data)))

    def count(_):
        tracked[0] += 1
    reliable = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
    best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(Clock, "/clock", clock, best)
    node.create_subscription(FusedObjectArray, FUSED, receive, reliable, raw=True)
    node.create_subscription(TrackedObjectArray, TRACKED, count, reliable, raw=True)

    def wait(ready, what):
        until = time.monotonic() + START_S
        while not ready():
            if time.monotonic() > until or any(p.poll() is not None for p in processes):
                raise RuntimeError(f"{what} không sẵn sàng sau {START_S} s, xem {folder}")
            rclpy.spin_once(node, timeout_sec=.02)
    with open(folder / "nodes.log", "w") as log, open(folder / "play.log", "w") as player:
        try:
            for name in NODES:
                run = [str(root / "install/dynamuhsim_perception/lib/dynamuhsim_perception" / name), "--ros-args", "--params-file",
                       str(params), "-p", "use_sim_time:=true", "-r", f"__node:={name}"]
                processes.append(start(["bash", "-c", f"source {shlex.quote(str(root / 'install/local_setup.bash'))} && exec {shlex.join(run)}"], log))
            wait(lambda: node.count_publishers(FUSED) == 1 and node.count_publishers(TRACKED) == 1
                 and node.count_subscribers(SCAN) and node.count_subscribers(HUMANS), "Tracker hoặc fusion")
            # Paused until the player and the nodes have found each other, so that the first messages are not lost.
            bag_play = start(["ros2", "bag", "play", str(bag), "--clock", "200", "--start-paused", "--disable-keyboard-controls",
                              "--read-ahead-queue-size", "2000", "--qos-profile-overrides-path", str(folder / "qos.yaml"),
                              "--topics", *PLAYED], player)
            processes.append(bag_play)
            resume = node.create_client(Resume, "/rosbag2_player/resume")
            wait(lambda: at[0] is not None and resume.service_is_ready() and all(node.count_publishers(t) == 1 for t in PLAYED), "ros2 bag play")
            until = time.monotonic() + MATCH_S
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
            resumed = resume.call_async(Resume.Request())
            wait(resumed.done, "Lệnh bắt đầu phát")
            while bag_play.poll() is None:
                rclpy.spin_once(node, timeout_sec=.02)
            if bag_play.returncode:
                raise RuntimeError(f"ros2 bag play dừng với mã {bag_play.returncode}, xem {folder / 'play.log'}")
            processes.pop()
            until = time.monotonic() + END_S
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError(f"Tracker hoặc fusion dừng giữa chừng, xem {folder / 'nodes.log'}")
        finally:
            stop(processes)
            node.destroy_node()
            rclpy.shutdown()
    if not fused:
        raise RuntimeError(f"Phát lại không cho ra {FUSED} nào, xem {folder}")
    return fused, tracked[0]


def sent(run):
    """How many messages of each played sensor topic the bag holds, and when (ns) the first of them arrived."""
    from check import read_bag

    counts, first = dict.fromkeys(PLAYED, 0), None
    for topic, ns, _ in read_bag(run, PLAYED):
        counts[topic] += 1
        first = ns if first is None and topic in (SCAN, HUMANS) else first
    if missing := [t for t in PLAYED if not counts[t]]:
        raise ValueError(f"{Path(run).name}: bag thiếu {', '.join(missing)} nên không phát lại được")
    return {"scan": counts[SCAN], "camera": counts[HUMANS]}, first


def work(task):
    """Passes of some runs. Each becomes a prepared run of its own, next to the recorded one it came from."""
    import replay
    from dynamuhsim_perception_msgs.msg import FusedObjectArray
    from rclpy.serialization import deserialize_message

    prepared = Path(task["prepared"])
    for run, number in task["passes"]:
        run = Path(run)
        head, (counts, first) = replay.load(prepared / run.name / "head.pkl"), sent(run)
        out = prepared / f"{run.name}~{number}"
        # Messages lost before the nodes were connected are a fault of this tool. Everything lost later is kept.
        for attempt in range(1, TRIES + 1):
            fused, tracked = play(run / "bag", Path(task["workspace"]), task["params"], out / "log")
            if fused[0][0] - first <= LATE_S * 1e9:
                break
        else:
            raise RuntimeError(f"{out.name}: sau {TRIES} lần, đầu ra vẫn bắt đầu muộn {(fused[0][0] - first) * 1e-9:.1f} s. Máy đang quá tải?")
        messages = [(ns, deserialize_message(data, FusedObjectArray)) for ns, data in fused]
        arrived = {"tracked": tracked, "fused": len(fused), "attempts": attempt}
        replay.save(out / "head.pkl", head | {"run": out.name, "source": run.name, "pass": number, "repeat": None,
                                              "sightings": replay.sightings(messages), "live": counts | arrived})
        replay.save(out / "recorded.pkl", fused)
        replay.save_reference(out, messages, head["reference"])
