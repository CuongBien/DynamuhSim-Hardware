"""Build what the evaluation needs from the checked out code, and run programs inside that build."""

import hashlib
import os
from pathlib import Path
import platform
import shlex
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
PKG, ROS2 = HERE.parents[1], HERE.parents[2]
REPO = ROS2.parent
CACHE = Path.home() / ".cache/dynamuhsim_ablation"
ORIGINAL = "1678a65"  # Full52 and V3 before E1-E3
ORIGINAL_V4 = "9a2e09c"  # feat/social-v4-uncertainty as merged, before V4+
USED = ("ros2/mecanum_social_grid", "ros2/dynamuhsim_perception", "ros2/dynamuhsim_perception_msgs", "ros2/dynamuhsim_navigation")


def git(*args, **kwargs):
    return subprocess.run(["git", "-C", str(REPO), *args], check=True, capture_output=True, **kwargs).stdout


def code_state():
    """Commit, branch, and every used file that differs from the commit."""
    changed = git("status", "--porcelain", "--untracked-files=all", "--", *USED, text=True).splitlines()
    return {"commit": git("rev-parse", "HEAD", text=True).strip(), "branch": git("branch", "--show-current", text=True).strip(),
            "changed": [line[3:] for line in changed],
            "diff_sha256": hashlib.sha256(git("diff", "HEAD", "--", *USED)).hexdigest() if changed else None}


def finish(folder, make):
    """Fill a cache folder once. A build that stops halfway is never mistaken for a finished one."""
    if not (folder / "done").is_file():
        shutil.rmtree(folder, ignore_errors=True)
        folder.mkdir(parents=True)
        make(folder)
        (folder / "done").touch()
    return folder


def original_scripts(name=ORIGINAL):
    """The forecast node of an older commit: ORIGINAL for E0, ORIGINAL_V4 for V4."""
    try:
        commit = git("rev-parse", "--verify", f"{name}^{{commit}}", text=True).strip()
    except subprocess.CalledProcessError:
        raise ValueError(f"Repo này không có commit {name} (cần cho E0 hoặc V4). Chạy git fetch --unshallow") from None
    path = "ros2/mecanum_social_grid/scripts"

    def make(folder):
        subprocess.run(["tar", "x", "-C", str(folder)], input=git("archive", commit, path), check=True)
    return finish(CACHE / f"original-{commit[:12]}", make) / path


def shell(command, *setups, log=None, env=None):
    """Run in a clean ROS environment, whatever the terminal has sourced. Raises with the end of stderr."""
    ros = Path("/opt/ros") / os.environ.get("ROS_DISTRO", "jazzy") / "setup.bash"
    if not ros.is_file():
        raise ValueError(f"Thiếu {ros}. Công cụ cần ROS 2 Jazzy có nav2_mppi_controller")
    keep = {k: v for k, v in os.environ.items() if k in ("HOME", "PATH", "USER", "LANG", "PYTHONPATH", "LD_LIBRARY_PATH")
            or k.startswith(("CUDA", "XDG", "DYNAMUHSIM_SOCIAL"))}
    # One compiler at a time on a Jetson, like setup_social.sh: its memory is small.
    jobs = os.environ.get("CMAKE_BUILD_PARALLEL_LEVEL") or (1 if platform.machine() == "aarch64" else min(4, os.cpu_count()))
    keep |= {"MAKEFLAGS": f"-j{jobs}", "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "PYTHONPYCACHEPREFIX": str(CACHE / "pycache"),
             "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "ROS_LOG_DIR": str(CACHE / "log"), **(env or {})}
    source = " && ".join(f"source {shlex.quote(str(s))}" for s in (ros, *setups))
    done = subprocess.run(["bash", "-c", f"{source} && exec {shlex.join(map(str, command))}"], env=keep, capture_output=True)
    if log:
        Path(log).write_bytes(done.stdout + done.stderr)
    if done.returncode:
        tail = done.stderr.decode(errors="replace").strip().splitlines()[-12:]
        raise RuntimeError(f"{' '.join(Path(str(c)).name for c in command[:3])} dừng với mã {done.returncode}:\n  " + "\n  ".join(tail))
    return done.stdout


def build():
    """Messages, critic, models, optimizer_probe and fusion_replay of the checked out code: (setup.bash, both programs).

    Rebuilt only when one of these files changes. About two minutes on a PC, longer on a Jetson.
    """
    fusion = ROS2 / "dynamuhsim_perception"
    sources = [p for folder in (ROS2 / "dynamuhsim_perception_msgs", PKG / "msg", PKG / "src", PKG / "model", PKG / "config",
                                fusion / "include") for p in sorted(folder.rglob("*")) if p.is_file()]
    sources += [PKG / n for n in ("CMakeLists.txt", "package.xml", "critics.xml", "test/optimizer_probe.cpp")]
    sources += [fusion / "src/sensor_fusion.cpp", HERE / "fusion_replay.cpp"]
    digest = hashlib.sha256()
    for path in sources:
        digest.update(f"{path.relative_to(ROS2)} {path.stat().st_size}\n".encode() + path.read_bytes())

    def make(folder):
        print("Build lần đầu cho phiên bản code này, khoảng hai phút trên PC, Jetson lâu hơn...", flush=True)
        shell(["colcon", "--log-base", folder / "log", "build", "--build-base", folder / "build", "--install-base",
               folder / "install", "--base-paths", ROS2 / "dynamuhsim_perception_msgs", PKG,
               "--cmake-args", "-DBUILD_TESTING=ON", "-DCMAKE_BUILD_TYPE=Release"], log=folder / "build.log")
        shell(["cmake", "--build", folder / "build/mecanum_social_grid", "--target", "optimizer_probe"], log=folder / "probe.log")
        # The fusion core has no ROS, OpenCV or CUDA in it, unlike its package.
        shell(["c++", "-std=c++17", "-O2", f"-I{fusion / 'include'}", HERE / "fusion_replay.cpp", fusion / "src/sensor_fusion.cpp",
               "-o", folder / "fusion_replay"])
    done = finish(CACHE / f"build-{digest.hexdigest()[:16]}", make)
    return done / "install/setup.bash", done / "build/mecanum_social_grid/optimizer_probe", done / "fusion_replay"


def step(task, path, setup, domain):
    """One step of replay.py in its own process."""
    import json

    path.write_text(json.dumps(task))
    navigation = str(ROS2 / "dynamuhsim_navigation")
    inherited = os.environ.get("PYTHONPATH")
    shell([sys.executable, HERE / "replay.py", path], setup, env={
        "ROS_DOMAIN_ID": str(domain), "DYNAMUHSIM_SOCIAL_BACKEND": task.get("backend", "cpu"),
        "PYTHONPATH": f"{navigation}:{inherited}" if inherited else navigation})
