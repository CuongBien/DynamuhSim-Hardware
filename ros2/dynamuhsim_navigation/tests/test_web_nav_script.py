"""Check start_web_nav.sh workspace choice and social defaults with a stub ros2. Starts no node."""

from pathlib import Path
import os
import subprocess

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "start_web_nav.sh"
pytestmark = pytest.mark.skipif(not Path("/opt/ros/jazzy/setup.bash").is_file(), reason="needs ROS 2 Jazzy")


def workspace(home, name, v3=True):
    install = home / name / "install"
    share = install / "mecanum_social_grid/share/mecanum_social_grid"
    (share / "msg").mkdir(parents=True)
    if v3:
        (share / "msg/SocialDecision.msg").touch()
    (share / "model").mkdir()
    (share / "model/stgcnn_eth.onnx").write_text("model")
    stub = install / "bin/ros2"
    stub.parent.mkdir()
    stub.write_text(f'#!/bin/bash\nif [[ "$1" == launch ]]; then printf "ARG %s\\n" "$@"; else echo "{share}"; fi\n')
    stub.chmod(0o755)
    (install / "local_setup.bash").write_text(f'export PATH="{stub.parent}:$PATH"\n')
    return home / name


@pytest.fixture
def home(tmp_path):
    engine = tmp_path / ".dynamuhsim/models/yolo26n_fp16.engine"
    engine.parent.mkdir(parents=True)
    engine.touch()
    (tmp_path / "map.yaml").touch()
    return tmp_path


def run(home, *args, **env):
    clean = {k: v for k, v in os.environ.items() if not k.startswith("DYNAMUHSIM_")}
    result = subprocess.run(["bash", str(SCRIPT), str(home / "map.yaml"), *args], text=True,
                            capture_output=True, timeout=20,
                            env={**clean, "HOME": str(home), "DYNAMUHSIM_SOCIAL_PROFILE": "dual", **env})
    # ros2 launch keeps the last occurrence of an argument.
    sent = dict(s[4:].split(":=", 1) for s in result.stdout.splitlines() if s.startswith("ARG ") and ":=" in s)
    return result, sent


def social(sent):
    return tuple(sent.get(f"social_{k}") for k in ("mode", "source", "planning"))


def test_defaults_enable_fused_v3_and_can_be_overridden(home):
    workspace(home, "dynamuhsim_ros2_ws")
    assert social(run(home)[1]) == ("mppi", "fused", "predictive")
    assert social(run(home, "social_mode:=off")[1]) == ("off", "fused", "grid")
    assert social(run(home, "social_mode:=shadow", "social_source:=yolo_rgbd")[1]) == ("shadow", "yolo_rgbd", "grid")
    assert social(run(home, "social_planning:=grid")[1]) == ("mppi", "fused", "grid")
    assert run(home)[1]["social_profile"] == "dual"
    for profile in ("full52", "cv8"):
        old = run(home, f"social_profile:={profile}")[1]
        assert old["social_profile"] == profile and social(old) == ("mppi", "fused", "predictive")
    assert social(run(home, "social_profile:=eth")[1]) == ("mppi", "fused", "grid")
    eth = home / "dynamuhsim_ros2_ws/install/mecanum_social_grid/share/mecanum_social_grid/model/stgcnn_eth.onnx"
    for profile, weights in (("near_far", "stgcnn_far.onnx"), ("jmid", "jmid.onnx"), ("tutr", "tutr.onnx"), ("full52_robust", "stgcnn_robust.onnx"), ("tutr_robust", "tutr_robust.onnx")):
        result, _ = run(home, f"social_profile:={profile}")
        assert result.returncode == 1 and f"{weights} is missing" in result.stderr
        eth.with_name(weights).write_text("weights")
        assert social(run(home, f"social_profile:={profile}")[1]) == ("mppi", "fused", "predictive")
    assert social(run(home, "social_profile:=jmid_risk")[1]) == ("mppi", "fused", "predictive")  # the weights of jmid
    result, _ = run(home, "social_profile:=imm")
    assert result.returncode == 1 and "imm.yaml is missing" in result.stderr
    config = eth.parents[1] / "config/imm.yaml"
    config.parent.mkdir()
    config.write_text("parameters")
    assert social(run(home, "social_profile:=imm")[1]) == ("mppi", "fused", "predictive")
    eth.unlink()
    for profile, fails in (("dual", True), ("eth", True), ("full52", False), ("tutr", False), ("imm", False)):
        result, _ = run(home, f"social_profile:={profile}")
        assert (result.returncode == 1 and "ETH is missing" in result.stderr) == fails
    assert not any(key.startswith("camera_") for key in run(home)[1])


def test_depth_camera_guards_the_floor_unless_switched_off(home):
    workspace(home, "dynamuhsim_ros2_ws")
    layers = ("use_depth_costmap", "use_traversability_costmap")
    for args in ((), ("social_mode:=off",)):
        sent = run(home, *args)[1]
        assert [sent[key] for key in layers] == ["true", "true"]
        # The floor supervisor sits in the local command owner, the website bridge is another one.
        assert (sent["external_command_owner"], sent["use_traversability_safety"]) == ("true", "false")
    assert [run(home, *(f"{key}:=false" for key in layers))[1][key] for key in layers] == ["false", "false"]


def test_workspace_with_v3_wins_over_an_older_build(home):
    old, new = workspace(home, "dynamuhsim_ros2_ws", v3=False), workspace(home, "dynamuhsim_rooms_ws")
    assert f"workspace: {new}\n" in run(home)[0].stdout
    result, _ = run(home, DYNAMUHSIM_WS=str(old))
    assert result.returncode == 1 and "V3 is missing" in result.stderr
    assert social(run(home, "social_mode:=off", DYNAMUHSIM_WS=str(old))[1])[0] == "off"


def test_setup_default_workspace_is_first_when_both_have_v3(home):
    first = workspace(home, "dynamuhsim_ros2_ws")
    workspace(home, "dynamuhsim_rooms_ws")
    assert f"workspace: {first}\n" in run(home)[0].stdout


def test_missing_build_or_engine_stops_with_a_hint(home):
    assert "setup_social.sh" in run(home)[0].stderr
    workspace(home, "dynamuhsim_ros2_ws")
    (home / ".dynamuhsim/models/yolo26n_fp16.engine").unlink()
    result, sent = run(home)
    assert result.returncode == 1 and not sent and "social_mode:=off" in result.stderr
    assert run(home, "social_mode:=off")[0].returncode == 0
    assert run(home, "social_source:=depth")[0].returncode == 0
