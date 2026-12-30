"""Keep the controller's feasible motion feasible downstream, without hardware."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from dynamuhsim_control.motion_config import apply_strafe_policy  # noqa: E402
from dynamuhsim_control.social import social_overrides  # noqa: E402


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


@pytest.mark.parametrize("allow_strafe", [True, False])
@pytest.mark.parametrize("overlay", [None, "rviz_navigation.yaml"])
def test_hybrid_faces_the_path_then_strafes_near_the_goal_and_can_back_off(overlay, allow_strafe):
    config = load_profile(overlay)
    apply_strafe_policy(config, allow_strafe)
    controller = config["controller_server"]["ros__parameters"]["FollowPath"]
    angle = controller["PathAngleCritic"]
    assert angle["enabled"] and angle["max_angle_to_furthest"] <= 0.2
    assert 0.5 <= angle["threshold_to_consider"] <= 1.0
    assert (controller["vy_max"] > 0.0) is allow_strafe
    tree = ET.parse(ROOT / "config/navigate_with_backoff.xml")
    actions = [node.tag for node in tree.find(".//RoundRobin")]
    assert actions == ["BackUp", "Sequence", "Wait"]
    # Nav2 counts recoveries over the whole drive. 6 ended drives past several people as failed.
    assert int(tree.find(".//RecoveryNode[@name='NavigateRecovery']").get("number_of_retries")) >= 20
    # A Wait inside the pipeline would send a zero velocity to the moving robot.
    assert not tree.findall(".//PipelineSequence//Wait")
    assert config["controller_server"]["ros__parameters"]["failure_tolerance"] >= 1.5
    # The smoother filters recovery commands too: a zero limit would discard BackUp.
    speed = float(tree.find(".//BackUp").get("backup_speed"))
    assert config["velocity_smoother"]["ros__parameters"]["min_velocity"][0] <= -speed


def test_critic_weights_use_names_nav2_reads():
    controller = load_profile()["controller_server"]["ros__parameters"]["FollowPath"]
    for critic in controller["critics"]:
        assert "cost_weight" in controller[critic], critic


def test_file_based_profiles_keep_their_critics_and_add_the_forecast_cost():
    profiles = [ROOT / "config/nav2_mecanum.yaml", ROOT / "config/rviz_navigation.yaml"]
    extra = social_overrides(profiles, {"FollowPath.vy_max": 0.0, "FollowPath.motion_model": "DiffDrive"}, 8, "predictive")
    base = yaml.safe_load(profiles[1].read_text())["controller_server"]["ros__parameters"]["FollowPath"]["critics"]
    assert extra["FollowPath.critics"] == [*base, "SocialGridCritic"]
    assert extra["FollowPath.SocialGridCritic.cost_weight"] == 8.0
    assert extra["FollowPath.SocialGridCritic.lateral_speed"] == 0.0


def test_the_joint_forecast_brings_its_own_planner_settings_and_changes_no_other_profile():
    from dynamuhsim_control.social import HORIZONS, JMID, JMID_RISK, NEAR_FAR

    assert HORIZONS == {"near_far": NEAR_FAR, "jmid": JMID, "jmid_risk": JMID_RISK} and set(JMID) - set(NEAR_FAR) == {"corridor_ahead"}
    profiles = [ROOT / "config/nav2_mecanum.yaml", ROOT / "config/rviz_navigation.yaml"]
    extra = social_overrides(profiles, {"FollowPath.vy_max": 0.0, "FollowPath.motion_model": "DiffDrive"}, 8, "predictive", horizons=JMID)
    critic = {k.rsplit(".", 1)[1]: v for k, v in extra.items() if "SocialGridCritic." in k}
    assert critic["accept_probability"] < critic["enter_probability"] <= critic["far_enter"] < 1 and critic["proximity_weight"] == 12.0


def test_both_joint_forecasts_pass_people_in_a_corridor_and_no_other_profile_does():
    from dynamuhsim_control.social import HORIZONS

    profiles = [ROOT / "config/nav2_mecanum.yaml"]
    for name, horizons in {**HORIZONS, "dual": None}.items():
        extra = social_overrides(profiles, {}, 8, "predictive", horizons=horizons)
        ahead = extra.get("FollowPath.SocialGridCritic.corridor_ahead")
        assert (isinstance(ahead, float) and 4 <= ahead <= 8) if name.startswith("jmid") else ahead is None


def test_a_late_answer_of_a_busy_computer_does_not_end_a_drive():
    import xml.etree.ElementTree as ElementTree

    navigator = yaml.safe_load((ROOT / "config/nav2_mecanum.yaml").read_text())["bt_navigator"]["ros__parameters"]
    assert navigator["default_server_timeout"] >= 1000
    tree = ElementTree.parse(ROOT / "config/navigate_with_backoff.xml").getroot()
    # Nav2's own conditions give up after a short gap in the localisation, or when somebody stands on the goal
    assert not [e.tag for e in tree.iter() if e.tag.startswith("WouldA")]
    checks = [e.get("error_codes_to_check").split(";") for e in tree.iter("AreErrorCodesPresent")]
    assert checks and not {"0", "102", "202", "205", "206", "208"} & {code for codes in checks for code in codes}


def test_only_jmid_risk_weighs_the_severity_and_looks_for_a_way_out():
    from dynamuhsim_control.social import HORIZONS, JMID_RISK

    new = {"risk_aware", "stuck_after", "crowd", "scenario_error", "scenario_error_growth"}
    assert new <= set(JMID_RISK) and JMID_RISK["risk_aware"] is True and 0 < JMID_RISK["stuck_after"] < 8 and JMID_RISK["crowd"] > 1
    assert not any(new & set(values) for name, values in HORIZONS.items() if name != "jmid_risk")
    # ROS refuses a parameter whose type differs from the declared one
    assert all(isinstance(value, (bool, float)) for value in JMID_RISK.values())


def test_near_far_brings_its_own_planner_settings_and_dual_keeps_the_defaults():
    from dynamuhsim_control.social import NEAR_FAR

    profiles = [ROOT / "config/nav2_mecanum.yaml", ROOT / "config/rviz_navigation.yaml"]
    drive = {"FollowPath.vy_max": 0.0, "FollowPath.motion_model": "DiffDrive"}
    critic = "FollowPath.SocialGridCritic."
    extra = social_overrides(profiles, drive, 8, "predictive", horizons=NEAR_FAR)
    assert {k: extra[critic + k] for k in NEAR_FAR} == NEAR_FAR
    assert NEAR_FAR["accept_probability"] < NEAR_FAR["enter_probability"] <= NEAR_FAR["far_enter"] < 1
    assert not any(critic + k in social_overrides(profiles, drive, 8, "predictive") for k in NEAR_FAR)
