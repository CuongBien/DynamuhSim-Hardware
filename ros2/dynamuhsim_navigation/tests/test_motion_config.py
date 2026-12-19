"""Keep the controller's feasible motion feasible downstream, without hardware."""
from pathlib import Path
import sys

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from dynamuhsim_control.motion_config import apply_strafe_policy  # noqa: E402


def load_profile(overlay=None):
    config = yaml.safe_load((ROOT / "config/nav2_mecanum.yaml").read_text())
    if overlay:
        extra = yaml.safe_load((ROOT / "config" / overlay).read_text())
        for name in ("controller_server", "velocity_smoother"):
            params = config[name]["ros__parameters"]
            for key, value in extra[name]["ros__parameters"].items():
                if isinstance(value, dict):
                    params[key].update(value)
                else:
                    params[key] = value
    return config


@pytest.mark.parametrize("overlay", [None, "rviz_navigation.yaml"])
def test_omni_commands_are_not_blocked_by_smoother(overlay):
    config = load_profile(overlay)
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = config["velocity_smoother"]["ros__parameters"]
    assert controller["motion_model"] == "Omni"
    maxima = (controller["vx_max"], controller["vy_max"], controller["wz_max"])
    minima = (controller["vx_min"], -controller["vy_max"], -controller["wz_max"])
    for axis in range(3):
        assert smoother["max_velocity"][axis] >= maxima[axis]
        assert smoother["min_velocity"][axis] <= minima[axis]
        assert smoother["max_accel"][axis] > 0.0
        assert smoother["max_decel"][axis] < 0.0


@pytest.mark.parametrize("overlay", [None, "rviz_navigation.yaml"])
def test_disabled_strafe_is_not_planned_then_discarded(overlay):
    config = load_profile(overlay)
    original = load_profile(overlay)["velocity_smoother"]["ros__parameters"]
    apply_strafe_policy(config, allow_strafe=False)
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]
    assert controller["motion_model"] == "DiffDrive"
    for key in ("vy_max", "vy_std", "ay_max", "ay_min"):
        assert controller[key] == 0.0
    smoother = config["velocity_smoother"]["ros__parameters"]
    for key in ("max_velocity", "min_velocity", "max_accel", "max_decel"):
        assert smoother[key][1] == 0.0
        assert smoother[key][0] == original[key][0]
        assert smoother[key][2] == original[key][2]


def test_enabled_strafe_preserves_custom_motion_limits():
    config = load_profile("rviz_navigation.yaml")
    expected = load_profile("rviz_navigation.yaml")
    apply_strafe_policy(config, allow_strafe=True)
    assert config == expected
