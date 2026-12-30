"""Check the standalone demo's launch contract without ROS or motor publishers."""

import os
from pathlib import Path
import shlex
import subprocess

import pytest


SCRIPT = Path(__file__).resolve().parents[3] / "start_social_demo.sh"


def invoke(*args):
    return subprocess.run(["bash", str(SCRIPT), *args, "--dry-run"],
                          text=True, capture_output=True, timeout=5,
                          env={**os.environ, "DYNAMUHSIM_SOCIAL_PROFILE": "dual"})


def command(result):
    assert result.returncode == 0, result.stderr
    line = next(line for line in result.stdout.splitlines() if line.startswith("Lệnh:"))
    return shlex.split(line.removeprefix("Lệnh:"))


@pytest.mark.parametrize("drive", ["diff_drive", "mecanum"])
@pytest.mark.parametrize("navigate", [False, True])
def test_live_camera_uses_local_owner_with_explicit_motor_gate(tmp_path, drive, navigate):
    map_yaml = tmp_path / "map with spaces.yaml"
    map_yaml.touch()
    args = [f"map:={map_yaml}", f"drive_mode:={drive}"]
    if navigate:
        args.append("--navigate")
    cmd = command(invoke(*args))
    assert cmd[:4] == ["ros2", "launch", "dynamuhsim_navigation", "navigation.launch.py"]
    assert f"map:={map_yaml}" in cmd
    assert f"drive_mode:={drive}" in cmd
    assert "external_command_owner:=false" in cmd
    for key in ("enable_motor_output", "auto_authorize_nav"):
        assert f"{key}:={str(navigate).lower()}" in cmd
    assert f"social_mode:={'mppi' if navigate else 'shadow'}" in cmd
    assert "rviz:=true" in cmd
    assert "social_backend:=tensorrt" in cmd
    assert "social_source:=fused" in cmd
    for key in ("use_depth_costmap", "use_traversability_costmap", "use_traversability_safety", "traversability_strict"):
        assert f"{key}:=true" in cmd


def test_synthetic_needs_no_map_and_never_starts_navigation():
    cmd = command(invoke("--synthetic", "map:=/missing.yaml", "scenario:=turning"))
    assert cmd == ["ros2", "launch", "mecanum_social_grid", "social_demo.launch.py",
                   "scenario:=turning", "rviz:=true", "social_backend:=tensorrt", "social_profile:=dual"]


@pytest.mark.parametrize("mode", [("--synthetic",), (), ("--navigate",)])
def test_eth_profile_forwarded_without_changing_mode(tmp_path, mode):
    map_yaml = tmp_path / "map.yaml"
    map_yaml.touch()
    args = [*mode, f"map:={map_yaml}"]
    full = command(invoke(*args))
    eth = command(invoke(*args, "social_profile:=eth"))
    assert "social_profile:=eth" in eth
    # ETH alone has no predictive planning, so it falls back to grid.
    assert eth == [s.replace("social_profile:=dual", "social_profile:=eth")
                   .replace("social_planning:=predictive", "social_planning:=grid") for s in full]
    assert invoke(*args, "social_profile:=typo").returncode == 2


@pytest.mark.parametrize("arg", ["enable_motor_output:=true", "auto_authorize_nav:=true",
                                 "external_command_owner:=true", "allow_strafe:=true",
                                 "nav2_params_file:=/tmp/custom.yaml"])
def test_reserved_overrides_cannot_bypass_demo_modes(arg):
    result = invoke(arg)
    assert result.returncode == 2
    assert "Lệnh:" not in result.stdout


@pytest.mark.parametrize("args", [("--synthetic", "--navigate"), ("drive_mode:=typo",),
                                  ("social_mode:=typo",), ("rviz:=typo",),
                                  ("social_backend:=typo",), ("social_source:=typo",),
                                  ("--synthetic", "scenario:=typo"), ("--unknown",),
                                  ("map:=/missing.yaml",)])
def test_invalid_options_fail_without_starting_anything(args):
    assert invoke(*args).returncode == 2


def test_keepout_must_match_or_be_explicit(tmp_path):
    map_yaml = tmp_path / "ktx.yaml"
    map_yaml.touch()
    unrelated = tmp_path / "corridor_new_keepout.yaml"
    unrelated.touch()
    assert not any(arg.startswith("keepout_mask:=") for arg in command(invoke(f"map:={map_yaml}")))
    matching = tmp_path / "ktx_keepout.yaml"
    matching.touch()
    assert f"keepout_mask:={matching}" in command(invoke(f"map:={map_yaml}"))
    assert f"keepout_mask:={unrelated}" in command(invoke(f"map:={map_yaml}", f"keepout_mask:={unrelated}"))
    assert not any(arg.startswith("keepout_mask:=") for arg in command(invoke(f"map:={map_yaml}", "keepout_mask:=")))
    assert invoke(f"map:={map_yaml}", "keepout_mask:=/missing.yaml").returncode == 2


def test_baseline_and_external_driver_options_are_forwarded(tmp_path):
    map_yaml = tmp_path / "ktx.yaml"
    map_yaml.touch()
    cmd = command(invoke(f"map:={map_yaml}", "--navigate", "social_mode:=off", "use_camera:=false", "rviz:=false"))
    assert "social_mode:=off" in cmd
    assert "rviz:=false" in cmd
    # ROS launch takes the last occurrence, allowing existing external drivers.
    assert [arg for arg in cmd if arg.startswith("use_camera:=")][-1] == "use_camera:=false"


def test_floor_supervisor_can_be_disabled_independently_of_depth(tmp_path):
    map_yaml = tmp_path / "ktx.yaml"
    map_yaml.touch()
    args = ("--navigate", f"map:={map_yaml}")
    cmd = command(invoke(*args, "use_traversability_safety:=false"))
    assert [arg for arg in cmd if arg.startswith("use_traversability_safety:=")] == [
        "use_traversability_safety:=false",
    ]
    assert "use_depth_costmap:=true" in cmd
    assert "use_traversability_costmap:=true" in cmd
    assert "use_camera:=true" in cmd
    assert invoke(*args, "use_traversability_safety:=false", "flat_floor_demo:=true").returncode == 2


def test_cpu_reference_requires_explicit_selection():
    assert "social_backend:=cpu" in command(invoke("--synthetic", "social_backend:=cpu"))


def test_only_live_mode_accepts_explicit_geometry(tmp_path):
    map_yaml = tmp_path / "ktx.yaml"
    map_yaml.touch()
    cmd = command(invoke(f"map:={map_yaml}", "social_source:=depth"))
    assert "social_source:=depth" in cmd
    assert "social_source:=fused" not in cmd
    assert invoke("--synthetic", "social_source:=yolo_rgbd").returncode == 2


@pytest.mark.parametrize("keepout", ["absent", "matching", "disabled", "explicit"])
def test_demo_arguments_are_accepted_by_ros2_launch_parser(tmp_path, keepout):
    api = pytest.importorskip("ros2launch.api.api")
    map_yaml = tmp_path / "map with spaces.yaml"
    map_yaml.touch()
    args = ["--navigate", f"map:={map_yaml}"]
    if keepout in ("matching", "disabled"):
        map_yaml.with_name("map with spaces_keepout.yaml").touch()
    if keepout == "disabled":
        args.append("keepout_mask:=")
    if keepout == "explicit":
        mask = tmp_path / "explicit mask.yaml"
        mask.touch()
        args.append(f"keepout_mask:={mask}")
    cmd = command(invoke(*args))
    parsed = dict(api.parse_launch_arguments(cmd[4:]))
    assert parsed["map"] == str(map_yaml)
    assert parsed["social_mode"] == "mppi"
    assert ("keepout_mask" in parsed) == (keepout in ("matching", "explicit"))


def test_mecanum_is_the_default_drive(tmp_path):
    map_yaml = tmp_path / "map.yaml"
    map_yaml.touch()
    assert "drive_mode:=mecanum" in command(invoke(f"map:={map_yaml}"))


def test_navigation_uses_predictive_planning_by_default(tmp_path):
    path = tmp_path / "test.yaml"
    path.touch()
    for args, planning in ((("--navigate",), "predictive"), ((), "grid"), (("--navigate", "social_mode:=off"), "grid"),
                           (("--navigate", "social_planning:=grid"), "grid")):
        assert f"social_planning:={planning}" in command(invoke(*args, f"map:={path}"))


@pytest.mark.parametrize("profile", ["full52", "cv8", "tutr", "imm", "full52_robust", "tutr_robust"])
def test_100_ms_models_plan_ahead_like_dual(tmp_path, profile):
    path = tmp_path / "test.yaml"
    path.touch()
    default = command(invoke("--navigate", f"map:={path}"))
    other = command(invoke("--navigate", f"map:={path}", f"social_profile:={profile}"))
    assert "social_planning:=predictive" in other
    assert other == [s.replace("social_profile:=dual", f"social_profile:={profile}") for s in default]


def test_predictive_requires_live_mppi(tmp_path):
    path = tmp_path / "test.yaml"
    path.touch()
    args = [f"map:={path}", "social_planning:=predictive"]
    cmd = command(invoke("--navigate", *args))
    assert "social_planning:=predictive" in cmd and "social_profile:=dual" in cmd
    assert "social_profile:=full52" in command(invoke("--navigate", *args, "social_profile:=full52"))
    assert "social_mode:=mppi" in cmd
    for extra in [(), ("--synthetic",), ("--navigate", "social_profile:=eth"),
                  ("--navigate", "social_mode:=off"), ("--navigate", "social_planning:=bad")]:
        assert invoke(*args, *extra).returncode == 2
