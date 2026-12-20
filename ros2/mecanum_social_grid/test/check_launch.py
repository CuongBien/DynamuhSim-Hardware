"""Exercise the installed navigation launch without starting ROS or any node."""

import runpy
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from ament_index_python.packages import get_package_share_directory
from dynamuhsim_control.drive import apply_drive_policy
from dynamuhsim_control.social import add_social_critic
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions

NAV = Path(get_package_share_directory("dynamuhsim_navigation"))
LAUNCH = runpy.run_path(str(NAV / "launch/navigation.launch.py"))
YAML = NAV / "config/nav2_mecanum.yaml"


def runtime(**options):
    context = LaunchContext()
    context.launch_configurations.update(
        nav2_params_file=str(YAML),
        odom_source="wheel_ekf",
        use_depth_costmap="false",
    )
    context.launch_configurations.update(options)
    tmp = tempfile.TemporaryDirectory()
    with tmp, patch.object(tempfile, "TemporaryDirectory", return_value=tmp):
        actions = LAUNCH["_nav2_bringup_setup"](context)
        return len(actions), yaml.safe_load((Path(tmp.name) / "nav2.yaml").read_text())


class LaunchTests(unittest.TestCase):
    def test_camera_default_and_external_driver(self):
        description = LAUNCH["generate_launch_description"]()
        for mode, override, expected in [
            ("off", None, "false"),
            ("shadow", None, "true"),
            ("mppi", None, "true"),
            ("shadow", "false", "false"),
            ("off", "true", "true"),
        ]:
            context = LaunchContext()
            context.launch_configurations["social_mode"] = mode
            if override is not None:
                context.launch_configurations["use_camera"] = override
            for action in description.entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            self.assertEqual(context.launch_configurations["use_camera"], expected)

    def test_modes_preserve_controller_and_safety(self):
        for opts in [
            {},
            {"use_depth_costmap": "true"},
            {"use_traversability_costmap": "true"},
            {"use_traversability_safety": "true"},
            {"odom_source": "lidar"},
        ]:
            count, baseline = runtime(**opts)
            self.assertEqual(runtime(social_mode="off", **opts), (count, baseline))
            self.assertEqual(
                runtime(social_mode="shadow", **opts), (count + 1, baseline)
            )
            active, cfg = runtime(social_mode="mppi", social_weight="3", **opts)
            self.assertEqual(active, count + 1)
            controller = cfg["controller_server"]["ros__parameters"]["FollowPath"]
            self.assertEqual(controller["critics"].pop(), "SocialGridCritic")
            self.assertEqual(
                controller.pop("SocialGridCritic"),
                {
                    "enabled": True,
                    "topic": "/social/grid",
                    "max_age": 0.25,
                    "cost_weight": 3.0,
                },
            )
            self.assertEqual(cfg, baseline)

    def test_reject_incompatible_configs(self):
        cfg = yaml.safe_load(YAML.read_text())
        for weight in ["nan", "inf", -1]:
            with self.assertRaises(ValueError):
                add_social_critic(cfg, weight)
        add_social_critic(cfg, 0)
        with self.assertRaises(ValueError):
            add_social_critic(cfg, 6.0)
        cfg = yaml.safe_load(YAML.read_text())
        cfg["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"] = "map"
        with self.assertRaises(ValueError):
            add_social_critic(cfg, 6.0)
        cfg = yaml.safe_load(YAML.read_text())
        cfg["controller_server"]["ros__parameters"]["FollowPath"]["critics"] = [
            "GoalCritic"
        ]
        with self.assertRaises(ValueError):
            add_social_critic(cfg, 6.0)


def lateral(cfg):
    smoother = cfg["velocity_smoother"]["ros__parameters"]
    mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    keys = ("max_velocity", "min_velocity", "max_accel", "max_decel")
    return [smoother[k][1] for k in keys], mppi["vy_max"]


def declared_default(name):
    for action in LAUNCH["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument) and action.name == name:
            return "".join(s.perform(LaunchContext()) for s in action.default_value)
    raise KeyError(name)


def location(include, context):
    # `location` is only expanded on execute; resolve the declared substitutions.
    source = include.launch_description_source
    return perform_substitutions(context, source._LaunchDescriptionSource__location)


class DriveTests(unittest.TestCase):
    """MPPI, velocity smoother and CommandOwner must agree on lateral motion."""

    def setUp(self):
        self.yaml = yaml.safe_load(YAML.read_text())
        self.mppi = self.yaml["controller_server"]["ros__parameters"]["FollowPath"]
        self.model = self.mppi["motion_model"]

    def expected(self, strafe=True):
        if self.model == "Omni" and strafe:
            vy, ay, ay_min = self.mppi["vy_max"], self.mppi["ay_max"], self.mppi["ay_min"]
            return [vy, -vy, ay, ay_min], vy
        return [0.0, 0.0, 0.0, 0.0], 0.0

    def test_branch_defaults_are_consistent(self):
        # The shipped YAML must already match what the launch enforces.
        self.assertEqual(self.model, "DiffDrive")  # feat/e09-fusion-stgcnn-diff
        self.assertEqual(lateral(self.yaml), self.expected())
        self.assertEqual(lateral(self.yaml), ([0.0, 0.0, 0.0, 0.0], 0.0))
        self.assertEqual(declared_default("allow_strafe"), "false")

    def test_launch_switch(self):
        smoother = self.yaml["velocity_smoother"]["ros__parameters"]
        for opts, strafe in [
            ({}, True),
            ({"allow_strafe": "true"}, True),
            ({"allow_strafe": "false"}, False),
            ({"allow_strafe": "false", "social_mode": "mppi"}, False),
            ({"social_mode": "shadow"}, True),
        ]:
            _, cfg = runtime(**opts)
            self.assertEqual(lateral(cfg), self.expected(strafe))
            # A locked axis is exactly +0.0 (no -0.0) at every smoother limit.
            for value in lateral(cfg)[0]:
                self.assertFalse(value == 0 and str(value).startswith("-"))
            mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
            self.assertEqual(mppi["motion_model"], self.model)
            out = cfg["velocity_smoother"]["ros__parameters"]
            for key in ("max_velocity", "min_velocity", "max_accel", "max_decel"):
                # X and theta limits are untouched.
                self.assertEqual(out[key][::2], smoother[key][::2])

    def test_models(self):
        cfg = yaml.safe_load(YAML.read_text())
        mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
        mppi.update(motion_model="DiffDrive", vy_max=0.2)
        self.assertEqual(apply_drive_policy(cfg, True), ("DiffDrive", 0.0, 0.0))
        self.assertEqual(lateral(cfg), ([0.0, 0.0, 0.0, 0.0], 0.0))
        cfg = yaml.safe_load(YAML.read_text())
        mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
        mppi.update(motion_model="Omni", vy_max=0.2, ay_max=1.5, ay_min=-1.5)
        self.assertEqual(apply_drive_policy(cfg, True), ("Omni", 0.2, 1.5))
        self.assertEqual(lateral(cfg), ([0.2, -0.2, 1.5, -1.5], 0.2))
        for change in ({"vy_max": 0.0}, {"ay_max": 0.0}, {"motion_model": "Ackermann"}):
            cfg = yaml.safe_load(YAML.read_text())
            mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
            mppi.update({"motion_model": "Omni", "vy_max": 0.2, "ay_max": 1.5, "ay_min": -1.5, **change})
            with self.assertRaises(ValueError):
                apply_drive_policy(cfg, True)
        cfg = yaml.safe_load(YAML.read_text())
        cfg["controller_server"]["ros__parameters"]["FollowPath"]["plugin"] = "other"
        before = yaml.safe_dump(cfg)
        self.assertIsNone(apply_drive_policy(cfg, True))
        self.assertEqual(yaml.safe_dump(cfg), before)

    def test_social_fusion_include(self):
        context = LaunchContext()
        context.launch_configurations.update(
            nav2_params_file=str(YAML), odom_source="wheel_ekf", use_depth_costmap="false",
            social_mode="mppi", social_reverse_beam_time="false",
        )
        tmp = tempfile.TemporaryDirectory()
        with tmp, patch.object(tempfile, "TemporaryDirectory", return_value=tmp):
            actions = LAUNCH["_nav2_bringup_setup"](context)
        # Scoped GroupAction only expands on execute; read its declared actions.
        (include,) = [
            e for a in actions for e in getattr(a, "_GroupAction__actions", [])
            if isinstance(e, IncludeLaunchDescription)
            and "social_fusion" in location(e, context)
        ]
        def text(value):
            return value if isinstance(value, str) else perform_substitutions(context, value)

        args = {text(k): text(v) for k, v in include.launch_arguments}
        self.assertEqual(
            args, {"social_mode": "mppi", "reverse_beam_time": "false", "use_sim_time": "false"}
        )


if __name__ == "__main__":
    unittest.main()
