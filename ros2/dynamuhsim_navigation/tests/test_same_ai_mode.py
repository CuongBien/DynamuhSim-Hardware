"""Website and terminal must drive with the same AI mode, from nodes of the same checkout. Starts no node."""

import os
from pathlib import Path
import shlex
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[3]
KEYS = ("social_mode", "social_source", "social_profile", "social_planning", "drive_mode", "social_lidar_movers", "social_memory",
        "social_fused_ids", "social_warm_start", "social_weight", "social_backend")
pytestmark = pytest.mark.skipif(not Path("/opt/ros/jazzy/setup.bash").is_file(), reason="needs ROS 2 Jazzy")


def built(home, name, checkout=None, second=0):
    """A fake built workspace whose ros2 prints its arguments."""
    ws, share = home / name, home / name / "install/mecanum_social_grid/share/mecanum_social_grid"
    for folder in (share / "msg", share / "model", ws / "install/bin", ws / "build/mecanum_social_grid"):
        folder.mkdir(parents=True)
    (share / "msg/SocialDecision.msg").touch()
    for model in ("stgcnn_eth.onnx", "stgcnn_far.onnx", "jmid.onnx"):
        (share / "model" / model).write_text("model")
    stub = ws / "install/bin/ros2"
    stub.write_text(f'#!/bin/bash\nif [[ "$1" == launch ]]; then printf "ARG %s\\n" "$@"; else echo "{share}"; fi\n')
    stub.chmod(0o755)
    (ws / "install/local_setup.bash").write_text(f'export PATH="{stub.parent}:$PATH"\n')
    if checkout:
        build = ws / "build/mecanum_social_grid"
        (build / "CMakeCache.txt").write_text(f"CMAKE_HOME_DIRECTORY:INTERNAL={checkout}/ros2/mecanum_social_grid\n")
        (build / "colcon_build.rc").touch()
        os.utime(build / "colcon_build.rc", (10**9 + second, 10**9 + second))
    return ws


@pytest.fixture
def home(tmp_path):
    engine = tmp_path / ".dynamuhsim/models/yolo26n_fp16.engine"
    engine.parent.mkdir(parents=True)
    engine.touch()
    (tmp_path / "maps").mkdir()
    (tmp_path / "maps/room.yaml").touch()
    return tmp_path


def bash(home, script, *args, **env):
    clean = {k: v for k, v in os.environ.items() if not k.startswith("DYNAMUHSIM_")}
    return subprocess.run(["bash", str(ROOT / script), *args], text=True, capture_output=True, timeout=30,
                          env={**clean, "HOME": str(home), **env})


def web(home, *args, **env):
    result = bash(home, "start_web_nav.sh", str(home / "maps/room.yaml"), *args, **env)
    assert result.returncode == 0, result.stderr
    return result.stdout, dict(s[4:].split(":=", 1) for s in result.stdout.splitlines() if s.startswith("ARG ") and ":=" in s)


def terminal(home, *args, **env):
    result = bash(home, "start_social_demo.sh", "--navigate", "--dry-run", f"map:={home / 'maps/room.yaml'}", *args, **env)
    assert result.returncode == 0, result.stderr
    line = next(s for s in result.stdout.splitlines() if s.startswith("Lệnh:"))
    return result.stdout, dict(s.split(":=", 1) for s in shlex.split(line) if ":=" in s)


def resolved(sent):
    """What navigation.launch.py makes of these arguments, defaults included."""
    from dynamuhsim_control.social_launch import social_arguments
    from launch import LaunchContext
    from launch.utilities import perform_substitutions

    context = LaunchContext()
    context.launch_configurations.update(sent)
    for argument in social_arguments():
        if argument.name not in context.launch_configurations:
            context.launch_configurations[argument.name] = perform_substitutions(context, argument.default_value)
    context.launch_configurations.setdefault("drive_mode", "mecanum")
    return {key: context.launch_configurations[key] for key in KEYS}


@pytest.mark.parametrize("args, env", [
    ((), {}), (("social_profile:=near_far",), {}), (("social_profile:=jmid",), {}), ((), {"DYNAMUHSIM_SOCIAL_PROFILE": "near_far"}),
    (("social_profile:=full52",), {}), (("social_mode:=off",), {}), (("social_source:=yolo_rgbd",), {}),
    (("drive_mode:=diff_drive", "social_lidar_movers:=false", "social_profile:=near_far"), {}),
])
def test_website_and_terminal_drive_with_the_same_mode(home, args, env):
    built(home, "dynamuhsim_ros2_ws", ROOT)
    (text, sent), (other_text, other) = web(home, *args, **env), terminal(home, *args, **env)
    assert resolved(sent) == resolved(other)
    line = next(s.strip() for s in text.splitlines() if s.strip().startswith("AI: "))
    assert line in [s.strip() for s in other_text.splitlines()]
    if resolved(sent)["social_mode"] != "off":
        assert f"lidar_outside_camera={resolved(sent)['social_lidar_movers']}" in line


def test_scripts_and_launch_file_have_the_same_defaults(home):
    built(home, "dynamuhsim_ros2_ws", ROOT)
    assert resolved(web(home)[1]) == resolved({})


def test_the_method_of_this_checkout_is_one_word_in_one_file(home):
    word = (ROOT / "ros2/dynamuhsim_navigation/config/social_profile.txt").read_text().strip()
    built(home, "dynamuhsim_ros2_ws", ROOT)
    assert word == resolved({})["social_profile"] == web(home)[1]["social_profile"] == terminal(home)[1]["social_profile"]


def test_near_far_brings_the_lidar_walkers_only_with_the_fusion():
    assert resolved({"social_profile": "near_far"})["social_lidar_movers"] == "true"
    assert resolved({"social_profile": "jmid_risk"})["social_lidar_movers"] == "true"
    assert resolved({"social_profile": "jmid"})["social_lidar_movers"] == "true"
    assert resolved({"social_profile": "jmid", "social_lidar_movers": "false"})["social_lidar_movers"] == "false"
    assert resolved({"social_profile": "near_far", "social_source": "yolo_rgbd"})["social_lidar_movers"] == "false"
    assert resolved({"social_profile": "dual"})["social_lidar_movers"] == "false"


def test_people_out_of_sight_are_remembered_where_the_forecast_reaches_far_enough():
    for profile in ("near_far", "jmid", "jmid_risk"):
        assert resolved({"social_profile": profile})["social_memory"] == "2.5"
    for profile in ("dual", "full52", "tutr"):
        assert resolved({"social_profile": profile})["social_memory"] == "0.0"


def test_nodes_come_from_the_checkout_of_the_script(home):
    other = built(home, "dynamuhsim_ros2_ws", "/another/checkout", 50)
    refused = bash(home, "start_web_nav.sh", str(home / "maps/room.yaml"))
    assert refused.returncode == 1 and "belong to another branch" in refused.stderr and "ARG" not in refused.stdout
    built(home, "dynamuhsim_a_ws", ROOT, 10)
    newest = built(home, "dynamuhsim_b_ws", ROOT, 20)
    built(home, "dynamuhsim_c_ws", ROOT, 5)
    assert f"workspace: {newest}\n" in web(home)[0]
    mixed = bash(home, "start_web_nav.sh", str(home / "maps/room.yaml"), DYNAMUHSIM_WS=str(other))
    assert mixed.returncode == 1 and "was built from /another/checkout" in mixed.stderr
    for script in ("v4.sh", "setup_social.sh"):
        result = bash(home, script, *(("room",) if script == "v4.sh" else ()), DYNAMUHSIM_WS=str(other), V4_DRY="1",
                      DYNAMUHSIM_LOG_DIR=str(home / "log"))
        assert result.returncode == 1 and "/another/checkout" in result.stdout + result.stderr, script


def test_bridge_comes_from_the_website_of_the_same_branch(home):
    ws = built(home, "dynamuhsim_ros2_ws", ROOT)
    bridge = lambda **env: bash(home, "v4.sh", "bridge", "readonly", V4_DRY="1", DYNAMUHSIM_WS=str(ws), **env).stdout.split()[1]
    end = "/pbl6-web-bridge/jetson_bridge/start.sh"
    assert bridge() == f"{home}/DynamuhSim-Website{end}"
    assert bridge(DYNAMUHSIM_WEBSITE="/some/site") == f"/some/site{end}"
    same = home / f"DynamuhSim-Website{ROOT.name.removeprefix('DynamuhSim-Hardware')}"
    same.mkdir(exist_ok=True)
    assert bridge() == f"{same}{end}"


def test_v4_menu_starts_both_with_the_same_mode(home):
    ws = built(home, "dynamuhsim_ros2_ws", ROOT)
    lines = {}
    for command in ("web", "nav"):
        dry = bash(home, "v4.sh", command, "room", "social_profile:=near_far", V4_DRY="1", DYNAMUHSIM_WS=str(ws))
        assert dry.returncode == 0, dry.stderr
        words = shlex.split(dry.stdout.strip().splitlines()[-1])
        args = words[2:] + (["--dry-run"] if command == "nav" else [])
        out = bash(home, Path(words[1]).name, *args).stdout
        lines[command] = next(s.strip() for s in out.splitlines() if s.strip().startswith("AI: "))
    assert lines["web"] == lines["nav"]
